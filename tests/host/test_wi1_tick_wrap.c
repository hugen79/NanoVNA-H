#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(cond) \
  do { \
    if (!(cond)) { \
      fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
      exit(1); \
    } \
  } while (0)

typedef uint32_t systime_t;

// ChibiOS F072 tick configuration: chconf.h:44,51 (100 kHz, 32-bit)
#define CH_CFG_ST_FREQUENCY 100000u
#define MS2ST(msec) ((systime_t)((((uint64_t)(msec)) * CH_CFG_ST_FREQUENCY + 999ULL) / 1000ULL))
#define US2ST(usec) ((systime_t)((((uint64_t)(usec)) * CH_CFG_ST_FREQUENCY + 999999ULL) / 1000000ULL))

// nanovna.h:408,418
#define DELAY_BANDCHANGE_3000 US2ST(3000u)
#define DELAY_BANDCHANGE_5000 US2ST(5000u)

// -------- 1. Sample gate (main.c:1045-1076) --------
static systime_t g_now;
static systime_t ready_time = 0;
static volatile uint16_t wait_count = 0;
static uint8_t cfg_bandwidth = 0;
static int g_reset_calls = 0;
static int g_dsp_calls = 0;

static inline systime_t chVTGetSystemTimeX(void) { return g_now; }

#define DSP_START(delay) \
  do { \
    ready_time = chVTGetSystemTimeX() + (delay); \
    wait_count = (uint16_t)(cfg_bandwidth + 2u); \
  } while (0)

// Exact gate predicate from main.c:1053-1065
static void i2s_lld_serve_rx_interrupt_sim(void) {
  uint16_t wait = wait_count;
  if (wait == 0 || (int32_t)(chVTGetSystemTimeX() - ready_time) < 0)
    return;
  if (wait >= cfg_bandwidth + 2u)
    g_reset_calls++;
  else
    g_dsp_calls++;
  wait_count = (uint16_t)(wait - 1u);
}

static void check_sample_gate_case(uint32_t start, uint32_t delay, uint8_t bw, uint32_t first_offset) {
  g_now = start;
  cfg_bandwidth = bw;
  g_reset_calls = 0;
  g_dsp_calls = 0;
  DSP_START(delay);

  uint32_t expected_callbacks = (uint32_t)bw + 2u;
  uint32_t accepted = 0;
  uint32_t max_ticks = delay + expected_callbacks * 25u + 50u;

  for (uint32_t k = 0; k < 400000u; k++) {
    uint32_t dt = (k == 0) ? first_offset : (first_offset + k * 25u);
    g_now = start + dt;
    uint16_t before = wait_count;
    i2s_lld_serve_rx_interrupt_sim();
    if (wait_count != before) {
      CHECK(dt >= delay);
      accepted++;
      if (wait_count == 0) {
        CHECK(dt <= max_ticks);
        CHECK(accepted == expected_callbacks);
        CHECK(g_reset_calls == 1);
        CHECK(g_dsp_calls == (int)(bw + 1u));
        // Extra callbacks with wait_count == 0 must be ignored
        g_now += 25u;
        i2s_lld_serve_rx_interrupt_sim();
        CHECK(wait_count == 0);
        CHECK(g_reset_calls == 1);
        CHECK(g_dsp_calls == (int)(bw + 1u));
        return;
      }
    }
    if (dt > max_ticks)
      break;
  }
  CHECK(0 && "sample gate stuck or failed to finish within bound");
}

static void test_sample_gate(void) {
  // Range required by WI-1: 0xFFFFFF00u .. 0x00000040u inclusive
  const uint32_t delays[] = {0u, 30u, DELAY_BANDCHANGE_3000, DELAY_BANDCHANGE_5000};
  for (size_t d = 0; d < sizeof(delays) / sizeof(delays[0]); d++) {
    uint8_t bw = (delays[d] == 30u) ? 3u : 0u;
    for (uint32_t start = 0xFFFFFF00u; ; start++) {
      // Check first callback at 0 ticks (instant) and at 25 ticks (typical DMA cadence)
      check_sample_gate_case(start, delays[d], bw, 0u);
      check_sample_gate_case(start, delays[d], bw, 25u);
      if (start == 0x00000040u)
        break;
    }
  }
  // Signed midpoint 0x7FFFFFFFu -> 0x80000000u boundary check
  for (uint32_t start = 0x7FFFFFF0u; start != 0x80000020u; start++) {
    check_sample_gate_case(start, 30u, 3u, 0u);
    check_sample_gate_case(start, DELAY_BANDCHANGE_3000, 3u, 10u);
  }
  puts("PASS: sample gate wrap-safe across 0xFFFFFF00..0x00000040 and 0x7FFFFFF0..0x80000020");
}

// -------- 2. Button repeat (ui.c:40-53, 259-319) --------
#define BUTTON_DOWN_LONG_TICKS MS2ST(500u)
#define BUTTON_REPEAT_TICKS    MS2ST(30u)
#define BUTTON_DEBOUNCE_TICKS  MS2ST(20u)

#define BUTTON_DOWN (1u << 0)
#define BUTTON_PUSH (1u << 1)
#define BUTTON_UP   (1u << 2)

#define EVT_BUTTON_SINGLE_CLICK 0x01u
#define EVT_BUTTON_DOWN_LONG    0x02u
#define EVT_UP                  0x04u
#define EVT_DOWN                0x08u
#define EVT_REPEAT              0x10u
#define EVT_TIMEOUT             0x8000u

static uint16_t g_hw_buttons = 0;
static uint16_t last_button = 0;
static systime_t last_button_down_ticks = 0;
static systime_t last_button_repeat_ticks = 0;

static void advance_ticks(uint32_t dt) { g_now += dt; }

static uint16_t btn_check_impl(int init_repeat_ticks) {
  systime_t ticks;
  for (int iter = 0; iter < 1000; iter++) {
    ticks = chVTGetSystemTimeX();
    if (ticks - last_button_down_ticks > BUTTON_DEBOUNCE_TICKS)
      break;
    advance_ticks(MS2ST(2u));
  }
  uint16_t status = 0;
  uint16_t cur_button = g_hw_buttons;
  uint16_t button_set = (last_button ^ cur_button) & cur_button;
  last_button_down_ticks = ticks;
  if (init_repeat_ticks)
    last_button_repeat_ticks = ticks;
  last_button = cur_button;
  if (button_set & BUTTON_PUSH)
    status |= EVT_BUTTON_SINGLE_CLICK;
  if (button_set & BUTTON_UP)
    status |= EVT_UP;
  if (button_set & BUTTON_DOWN)
    status |= EVT_DOWN;
  return status;
}

static uint16_t btn_check_sim(void) {
  return btn_check_impl(1);
}

static uint16_t btn_wait_release_sim(void) {
  for (int iter = 0; iter < 1000; iter++) {
    systime_t ticks = chVTGetSystemTimeX();
    systime_t dt = ticks - last_button_down_ticks;
    advance_ticks(MS2ST(10u));
    uint16_t cur_button = g_hw_buttons;
    uint16_t changed = last_button ^ cur_button;
    if (dt >= BUTTON_DOWN_LONG_TICKS && (cur_button & BUTTON_PUSH))
      return EVT_BUTTON_DOWN_LONG;
    if (changed & BUTTON_PUSH)
      return EVT_BUTTON_SINGLE_CLICK;
    if (changed) {
      last_button = cur_button;
      last_button_down_ticks = ticks;
      return 0;
    }
    if (dt > BUTTON_DOWN_LONG_TICKS &&
        (int32_t)(ticks - last_button_repeat_ticks) > 0) {
      uint16_t status = 0;
      if (cur_button & BUTTON_DOWN)
        status |= EVT_DOWN | EVT_REPEAT;
      if (cur_button & BUTTON_UP)
        status |= EVT_UP | EVT_REPEAT;
      last_button_repeat_ticks = ticks + BUTTON_REPEAT_TICKS;
      return status;
    }
  }
  return EVT_TIMEOUT;
}

static void reset_button_state(uint32_t now_ticks) {
  g_now = now_ticks;
  g_hw_buttons = 0;
  last_button = 0;
  last_button_down_ticks = 0;
  last_button_repeat_ticks = 0;
}

static void hold_and_verify_repeats(uint32_t press_ticks, uint16_t btn, uint16_t expect_evt, int target_repeats) {
  g_now = press_ticks;
  g_hw_buttons = btn;
  uint16_t first = btn_check_sim();
  CHECK(first == expect_evt);
  systime_t down_at = last_button_down_ticks;

  int repeats = 0;
  systime_t prev_repeat_ticks = 0;
  while (repeats < target_repeats) {
    uint16_t st = btn_wait_release_sim();
    CHECK(st == (expect_evt | EVT_REPEAT));
    // First repeat must fire right after BUTTON_DOWN_LONG_TICKS (within one 10 ms step + margin).
    systime_t elapsed_from_down = (g_now - MS2ST(10u)) - down_at;
    CHECK(elapsed_from_down > BUTTON_DOWN_LONG_TICKS);
    if (repeats == 0)
      CHECK(elapsed_from_down <= BUTTON_DOWN_LONG_TICKS + MS2ST(20u));
    else {
      systime_t since_prev = g_now - prev_repeat_ticks;
      CHECK(since_prev >= BUTTON_REPEAT_TICKS);
      CHECK(since_prev <= BUTTON_REPEAT_TICKS + MS2ST(20u));
    }
    prev_repeat_ticks = g_now;
    repeats++;
  }
  g_hw_buttons = 0;
  CHECK(btn_wait_release_sim() == 0);
}

static void test_button_repeat(void) {
  // 1) Hold across 32-bit tick wrap (press ~500 ms before wrap, and right at wrap)
  reset_button_state(0xFFFF3000u);
  hold_and_verify_repeats(0xFFFF3000u, BUTTON_UP, EVT_UP, 25);

  reset_button_state(0xFFFFFF00u);
  hold_and_verify_repeats(0xFFFFFF00u, BUTTON_DOWN, EVT_DOWN, 25);

  // 2) Initial press after > 5h 58m uptime while last_button_repeat_ticks == 0
  // Without btn_check() initializing last_button_repeat_ticks = ticks,
  // (int32_t)(0x80000100u - 0u) < 0 would suppress repeat for ~5.96 hours.
  reset_button_state(0x80000100u);
  hold_and_verify_repeats(0x80000100u, BUTTON_UP, EVT_UP, 10);

  reset_button_state(0xC0000000u);
  hold_and_verify_repeats(0xC0000000u, BUTTON_DOWN, EVT_DOWN, 10);

  // 3) Subsequent press > 5h 58m after a prior repeat
  reset_button_state(100000u);
  hold_and_verify_repeats(100000u, BUTTON_UP, EVT_UP, 5);
  hold_and_verify_repeats(last_button_repeat_ticks + 0x80000100u, BUTTON_UP, EVT_UP, 10);

  // 4) Negative control: without last_button_repeat_ticks = ticks on button-down,
  // holding at > 5h 58m uptime stalls beyond the 10 s poll bound.
  reset_button_state(0x80000100u);
  g_hw_buttons = BUTTON_UP;
  CHECK(btn_check_impl(0) == EVT_UP);
  CHECK(btn_wait_release_sim() == EVT_TIMEOUT);

  puts("PASS: button repeat wrap-safe across wrap and >5.96h uptime / stale-timestamp intervals");
}

int main(void) {
  test_sample_gate();
  test_button_repeat();
  return 0;
}
