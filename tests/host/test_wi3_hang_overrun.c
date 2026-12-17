#include <math.h>
#include <setjmp.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define HOST_CUSTOM_OSAL_HOOKS
#define HOST_CUSTOM_HAL_HOOKS
#include "tests/host/stubs/hal.h"

static GPIO_TypeDef host_gpioa, host_gpiob;
static TIM_TypeDef host_tim3;
static struct {
  uint32_t BDCR;
} host_rcc;

#define GPIOA (&host_gpioa)
#define GPIOB (&host_gpiob)
#define TIM3  (&host_tim3)
#define RCC   (&host_rcc)
#define STM32_RTCSEL_MASK 3u
#define STM32_RTCSEL_LSE  1u

#define GPIOA_LEVER1 1
#define GPIOA_PUSH   2
#define GPIOA_LEVER2 3
#define GPIOA_XP     4
#define GPIOA_YP     5
#define GPIOB_XN     6
#define GPIOB_YN     7
#define GPIOB_SD_CS  8

static inline void boardDFUEnter(void) {}

// Include real firmware translation units with minimal host stubs.
#define main firmware_main
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wsign-compare"
#pragma GCC diagnostic ignored "-Wundef"
#include "../../common.c"
#pragma GCC diagnostic ignored "-Wint-to-pointer-cast"
#include "../../data_storage.c"
#pragma GCC diagnostic pop
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wsign-compare"
#pragma GCC diagnostic ignored "-Wunused-variable"
#pragma GCC diagnostic ignored "-Wformat"
#pragma GCC diagnostic ignored "-Wundef"
#if defined(__GNUC__) && __GNUC__ >= 12
#pragma GCC diagnostic ignored "-Wdangling-pointer"
#endif
#include "../../main.c"
extern inline freq_t get_sweep_frequency(uint16_t type);
extern inline uint32_t get_backup_data32(uint16_t id);
extern inline void set_backup_data32(uint16_t id, uint32_t data);
#pragma GCC diagnostic ignored "-Waddress"
#pragma GCC diagnostic ignored "-Warray-bounds"
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#include "../../ui.c"
#include "../../fonts/Font6x10.c"
#pragma GCC diagnostic pop
#undef main

#define CHECK(cond) \
  do { \
    if (!(cond)) { \
      fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
      exit(1); \
    } \
  } while (0)

// -------- Host stubs & instrumentation --------
systime_t host_systime = 0;
GPIO_TypeDef host_gpioc;
RTC_TypeDef host_rtc;

const USBConfig usbcfg = {0};
USBDriver USBD1 = {0};
SerialUSBConfig serusbcfg = {&USBD1};
SerialUSBDriver SDU1 = {0, &serusbcfg, 0, 0};
SerialUSBDriver SD1 = {0, &serusbcfg, 0, 0};

pixel_t spi_buffer[SPI_BUFFER_SIZE];
uint8_t touch_cal_status = 0;
uint8_t redraw_request = 0;
uint16_t adc_vbat_value = 4000;

// Lock / I-class / S-class observability (SYN-09)
static int g_sys_lock_depth = 0;
static int g_lock_violations = 0;
static int g_dequeue_calls = 0;
static int g_reschedule_calls = 0;
static int g_enqueue_calls = 0;
static int g_usb_state_calls = 0;
static int g_sdu_disc_calls = 0;
static int g_sdu_cfg_calls = 0;
static int g_qreset_calls = 0;
static int g_usb_driver_state = 0;

// UI / draw observability (SYN-08)
static int g_draw_all_calls = 0;
static int g_lcd_flip_calls = 0;
static bool g_lcd_last_flip = false;
static uint16_t g_redraw_mask_acc = 0;
static bool g_abort_thread1_on_draw = false;
static jmp_buf g_thread1_jmp;

// I2S / dump WFI simulator (SYN-10)
static bool g_drive_i2s_in_wfi = false;
static int g_wfi_calls = 0;
static int g_i2s_callbacks = 0;
static int g_reset_dsp_calls = 0;
static int g_dsp_proc_calls = 0;
static audio_sample_t g_sample_fill_base = 1000;

static char g_shell_out[8192];
static size_t g_shell_out_len = 0;

static void reset_shell_out(void) {
  g_shell_out_len = 0;
  g_shell_out[0] = '\0';
}

static void record_kernel_call(void) {
  if (g_sys_lock_depth != 1)
    g_lock_violations++;
}

void chThdSleepMilliseconds(uint32_t ms) { host_systime += MS2ST(ms); }
void osalSysLock(void) { g_sys_lock_depth++; }
void osalSysUnlock(void) {
  if (g_sys_lock_depth <= 0)
    g_lock_violations++;
  else
    g_sys_lock_depth--;
}
void osalThreadDequeueNextI(threads_queue_t *tqp, msg_t msg) {
  (void)tqp; (void)msg;
  record_kernel_call();
  g_dequeue_calls++;
}
msg_t osalThreadEnqueueTimeoutS(threads_queue_t *tqp, systime_t time) {
  (void)tqp; (void)time;
  record_kernel_call();
  g_enqueue_calls++;
  return MSG_OK;
}
void osalOsRescheduleS(void) {
  record_kernel_call();
  g_reschedule_calls++;
}

int usbGetDriverStateI(void *usbp) {
  (void)usbp;
  g_usb_state_calls++;
  return g_usb_driver_state;
}
void sduDisconnectI(SerialUSBDriver *sdup) {
  (void)sdup;
  record_kernel_call();
  g_sdu_disc_calls++;
}
void sduConfigureHookI(SerialUSBDriver *sdup) {
  (void)sdup;
  record_kernel_call();
  g_sdu_cfg_calls++;
}
void qResetI(void *q) {
  (void)q;
  record_kernel_call();
  g_qreset_calls++;
}

int chvprintf(BaseSequentialStream *chp, const char *fmt, va_list ap) {
  (void)chp;
  if (g_shell_out_len >= sizeof(g_shell_out) - 1)
    return 0;
  int n = vsnprintf(g_shell_out + g_shell_out_len, sizeof(g_shell_out) - g_shell_out_len, fmt, ap);
  if (n > 0) {
    size_t add = (size_t)n;
    if (g_shell_out_len + add >= sizeof(g_shell_out))
      g_shell_out_len = sizeof(g_shell_out) - 1;
    else
      g_shell_out_len += add;
  }
  return n;
}

void palSetPadMode(GPIO_TypeDef *port, int bit, uint32_t mode) { (void)port; (void)bit; (void)mode; }
void startTimer(TIM_TypeDef *tim, uint32_t prescaler) { (void)tim; (void)prescaler; }
void initI2S(void *buffer, uint16_t count) { (void)buffer; (void)count; }
void initPal(void) {}
void initTimers(void) {}
void extStart(void) {}
void ext_channel_enable(uint16_t channel, uint16_t mode) { (void)channel; (void)mode; }
void adc_init(void) {}
uint16_t adc_single_read(uint32_t ch) { (void)ch; return 0; }
void adc_start_analog_watchdog(void) {}
void adc_stop_analog_watchdog(void) {}
int16_t adc_vbat_read(void) { return 4000; }
void i2c_set_timings(uint32_t t) { (void)t; }
void i2c_start(void) {}
void tlv320aic3204_init(void) {}
void tlv320aic3204_select(uint8_t ch) { (void)ch; }
void si5351_init(void) {}
void si5351_set_band_mode(uint16_t m) { (void)m; }
int si5351_set_frequency(uint32_t f, uint8_t p) { (void)f; (void)p; return 0; }
void si5351_set_frequency_offset(int32_t offset) { (void)offset; }
void si5351_set_power(uint8_t p) { (void)p; }
void si5351_set_tcxo(uint32_t x) { (void)x; }
uint32_t si5351_get_harmonic_lvl(uint32_t freq) { (void)freq; return 0; }
void rtc_init(void) {}
uint32_t rtc_get_FAT(void) { return 0; }
float rtc_get_cal(void) { return 0.0f; }
void rtc_set_cal(float ppm) { (void)ppm; }
uint32_t rtc_get_tr_bin(void) { return 0; }
uint32_t rtc_get_dr_bin(void) { return 0; }
void rtc_set_time(uint32_t dr, uint32_t tr) { (void)dr; (void)tr; }

int flash_erase_pages(uint32_t addr, uint32_t sz) { (void)addr; (void)sz; return 0; }
int flash_program_half_word_buffer(uint16_t *dst, uint16_t *data, uint16_t size) {
  (void)dst; (void)data; (void)size;
  return 0;
}

void vna_fft(float *data, int len, int dir) { (void)data; (void)len; (void)dir; }
void vna_sincosf(float angle, float *s, float *c) {
  float rad = angle * 6.283185307179586f;
  *s = sinf(rad);
  *c = cosf(rad);
}
float vna_expf(float x) { return expf(x); }
float vna_cbrtf(float x) { return cbrtf(x); }
void fft(float array[][2], const uint8_t dir) { (void)array; (void)dir; }
void calculate_gamma(float *gamma) { gamma[0] = 0.0f; gamma[1] = 0.0f; }
void fetch_amplitude(float *gamma) { calculate_gamma(gamma); }
void fetch_amplitude_ref(float *gamma) { calculate_gamma(gamma); }
void reset_dsp_accumerator(void) { g_reset_dsp_calls++; }
void dsp_process(audio_sample_t *capture, size_t length) { (void)capture; (void)length; g_dsp_proc_calls++; }

void lcd_init(void) {}
void lcd_clear_screen(void) {}
static int fill_x, fill_w, glyph_x, glyph_count;
void lcd_fill(int x, int y, int w, int h) { fill_x=x; fill_w=w; (void)y; (void)h; }
void lcd_bulk(int x, int y, int w, int h) { (void)x; (void)y; (void)w; (void)h; }
void lcd_line(int x0, int y0, int x1, int y1) { (void)x0; (void)y0; (void)x1; (void)y1; }
void lcd_blitBitmap(uint16_t x, uint16_t y, uint16_t width, uint16_t height, const uint8_t *bitmap) {
  (void)x; (void)y; (void)width; (void)height; (void)bitmap;
}
int lcd_drawchar_size(uint8_t ch, int x, int y, uint8_t size) { glyph_x=x; ++glyph_count; (void)y; return size * FONT_GET_WIDTH(ch); }
void lcd_drawfont(uint8_t ch, int x, int y) { (void)ch; (void)x; (void)y; }
void lcd_drawstring_size(const char *str, int x, int y, uint8_t size) { (void)str; (void)x; (void)y; (void)size; }
int lcd_printf(int x, int y, const char *fmt, ...) { (void)x; (void)y; (void)fmt; return 0; }
void lcd_read_memory(int x, int y, int w, int h, uint16_t *out) { (void)x; (void)y; (void)w; (void)h; (void)out; }
void lcd_set_background(uint16_t bg) { (void)bg; }
void lcd_set_colors(uint16_t fg, uint16_t bg) { (void)fg; (void)bg; }
void lcd_set_font(int type) { (void)type; }
void lcd_set_flip(bool flip) { g_lcd_flip_calls++; g_lcd_last_flip = flip; }

void plot_init(void) {}
int plot_printf(char *str, int len, const char *fmt, ...) { (void)str; (void)len; (void)fmt; return 0; }
void plot_set_measure_mode(uint8_t mode) { (void)mode; }
uint16_t plot_get_measure_channels(void) { return 0; }
void draw_all(void) {
  g_draw_all_calls++;
  if (g_abort_thread1_on_draw) {
    g_abort_thread1_on_draw = false;
    longjmp(g_thread1_jmp, 1);
  }
}
void request_to_redraw(uint16_t mask) { redraw_request |= (uint8_t)mask; g_redraw_mask_acc |= mask; }
void request_battery_redraw(void) {}
void request_to_draw_cells_behind_menu(void) {}
void request_to_draw_marker(uint16_t idx) { (void)idx; }
void redraw_marker(int8_t marker) { (void)marker; }
void set_area_size(uint16_t w, uint16_t h) { (void)w; (void)h; }
void update_grid(freq_t fstart, freq_t fstop) { (void)fstart; (void)fstop; }
const char *get_trace_typename(int t, int f) { (void)t; (void)f; return "LOGMAG"; }
const char *get_smith_format_names(int m) { (void)m; return "Re+Im"; }
const trace_info_t trace_info_list[MAX_TRACE_TYPE] = {{0}};
void marker_search(void) {}
void marker_search_dir(int16_t from, int16_t dir) { (void)from; (void)dir; }
int search_nearest_index(int x, int y, int t) { (void)x; (void)y; (void)t; return 0; }
int distance_to_index(int8_t t, uint16_t idx, int16_t x, int16_t y) { (void)t; (void)idx; (void)x; (void)y; return 0; }
void toogleStoredTrace(int t) { (void)t; }
uint8_t getStoredTraces(void) { return 0; }
float groupdelay_from_array(int i, const float *v) { (void)i; (void)v; return 0.0f; }
float real_cable_len = 0.0f;

DSTATUS disk_initialize(BYTE pdrv) { (void)pdrv; return 0; }
FRESULT f_mount(FATFS *fs, const TCHAR *path, BYTE opt) { (void)fs; (void)path; (void)opt; return FR_OK; }
FRESULT f_open(FIL *fp, const TCHAR *path, BYTE mode) { (void)fp; (void)path; (void)mode; return FR_NO_FILE; }
FRESULT f_read(FIL *fp, void *buff, UINT btr, UINT *br) { (void)fp; (void)buff; (void)btr; if (br) *br = 0; return FR_OK; }
FRESULT f_write(FIL *fp, const void *buff, UINT btw, UINT *bw) { (void)fp; (void)buff; (void)btw; if (bw) *bw = 0; return FR_OK; }
FRESULT f_close(FIL *fp) { (void)fp; return FR_OK; }
FRESULT f_opendir(DIR *dp, const TCHAR *path) { (void)dp; (void)path; return FR_NO_PATH; }
FRESULT f_closedir(DIR *dp) { (void)dp; return FR_OK; }
FRESULT f_readdir(DIR *dp, FILINFO *fno) { (void)dp; (void)fno; return FR_NO_FILE; }
FRESULT f_findnext(DIR *dp, FILINFO *fno) { (void)dp; (void)fno; return FR_NO_FILE; }
FRESULT f_unlink(const TCHAR *path) { (void)path; return FR_OK; }

void host_wfi_hook(void) {
  g_wfi_calls++;
  if (!g_drive_i2s_in_wfi) {
    if (wait_count)
      wait_count = 0;
    return;
  }
  if (g_wfi_calls > 64) {
    fprintf(stderr, "FAIL: WFI safety limit reached (wait_count=%u dump_len=%d)\n",
            (unsigned)wait_count, (int)dump_len);
    exit(1);
  }
  host_systime = ready_time;
  bool tc = (g_i2s_callbacks & 1) != 0;
  audio_sample_t *dst = tc ? (rx_buffer + AUDIO_BUFFER_LEN) : rx_buffer;
  for (uint16_t k = 0; k < AUDIO_BUFFER_LEN; k += 2) {
    audio_sample_t idx = (audio_sample_t)(g_i2s_callbacks * (AUDIO_BUFFER_LEN / 2) + (k / 2));
    dst[k] = (audio_sample_t)(g_sample_fill_base + idx);
    dst[k + 1] = (audio_sample_t)(-g_sample_fill_base - idx);
  }
  g_i2s_callbacks++;
  i2s_lld_serve_rx_interrupt(tc ? STM32_DMA_ISR_TCIF : STM32_DMA_ISR_HTIF);
}

// -------- Host state reset helper --------
static void reset_host_state(void) {
  load_default_properties();
  shell_stream = (BaseSequentialStream *)&SDU1;
  config._bandwidth = 0;
  config._vna_mode = 0x10;
  sweep_mode = SWEEP_ENABLE;
  wait_count = 0;
  dump_len = 0;
  dump_buffer = NULL;
  dump_selection = 0;
  shell_function = NULL;
  shell_nargs = 0;
  g_sys_lock_depth = 0;
  g_lock_violations = 0;
  g_dequeue_calls = 0;
  g_reschedule_calls = 0;
  g_enqueue_calls = 0;
  g_usb_state_calls = 0;
  g_sdu_disc_calls = 0;
  g_sdu_cfg_calls = 0;
  g_qreset_calls = 0;
  g_usb_driver_state = 0;
  g_draw_all_calls = 0;
  g_lcd_flip_calls = 0;
  g_lcd_last_flip = false;
  redraw_request = 0;
  g_redraw_mask_acc = 0;
  g_abort_thread1_on_draw = false;
  g_drive_i2s_in_wfi = false;
  g_wfi_calls = 0;
  g_i2s_callbacks = 0;
  g_reset_dsp_calls = 0;
  g_dsp_proc_calls = 0;
  host_gpioa.IDR = 0;
  update_frequencies();
  reset_shell_out();
}

// -------- Test 1: SYN-06 numeric keypad shift guard --------
static int num_keypad_scale_buggy(char *buf, int len, int c, uint8_t *canary) {
  int i = 0;
  while (buf[i] && buf[i] != '.') i++;
  uint16_t scale = (uint16_t)(c - KP_k + 1);
  scale += (uint16_t)(scale << 1);
  if (scale + i > NUMINPUT_LEN)
    scale = (uint16_t)(NUMINPUT_LEN - i);
  int iters = 0;
  do {
    char v = buf[i + 1];
    if (v == 0 || buf[i] == 0) {
      v = '0';
      buf[i + 2] = 0;
    }
    buf[i + 1] = buf[i];
    buf[i++] = v;
    iters++;
    if (*canary != 0xA5 || iters > 256)
      return iters;
    (void)len;
  } while (--scale);
  return iters;
}

static void test_syn06_keypad(void) {
  const int unit_keys[] = {KP_k, KP_M, KP_G, KP_m, KP_u, KP_n, KP_p};
  const char expected_prefix[] = {'m', 'u', 'n', 'p'};

  // 12 digits followed by every unit key must stay inside kp_buf without corrupting ui_mode
  for (size_t u = 0; u < sizeof(unit_keys) / sizeof(unit_keys[0]); u++) {
    reset_host_state();
    ui_mode = UI_KEYPAD;
    keypad_mode = KM_START;
    memset(kp_buf, 0x5A, sizeof(kp_buf));
    kp_buf[0] = '\0';

    int idx = 0;
    for (int d = 0; d < NUMINPUT_LEN; d++) {
      int kc = (d + 1) % 10;
      CHECK(num_keypad_click(kc, idx) == K_CONTINUE);
      idx = (int)strlen(kp_buf);
    }
    CHECK(idx == NUMINPUT_LEN);
    CHECK(strcmp(kp_buf, "123456789012") == 0);
    kp_buf[sizeof(kp_buf) - 1] = 0x5A; // sentinel at very end of kp_buf if unreached

    int res = num_keypad_click(unit_keys[u], idx);
    CHECK(res == K_DONE);
    CHECK(ui_mode == UI_KEYPAD);
    CHECK(strlen(kp_buf) < sizeof(kp_buf));

    if (unit_keys[u] >= KP_k && unit_keys[u] <= KP_G) {
      CHECK(strcmp(kp_buf, "123456789012") == 0);
      CHECK((unsigned char)kp_buf[NUMINPUT_LEN + 1] == 0x5A);
    } else {
      char want[16] = "123456789012";
      want[12] = expected_prefix[unit_keys[u] - KP_m];
      want[13] = '\0';
      CHECK(strcmp(kp_buf, want) == 0);
    }
  }

  // 11 digits + period + k/M/G shifts 1 digit safely within kp_buf[NUMINPUT_LEN + 2]
  reset_host_state();
  ui_mode = UI_KEYPAD;
  strcpy(kp_buf, "12345678901.");
  CHECK(num_keypad_click(KP_G, 12) == K_DONE);
  CHECK(strcmp(kp_buf, "123456789010.") == 0);

  // Normal decimal shift sanity check: "1.5" + M -> "1500000."
  reset_host_state();
  strcpy(kp_buf, "1.5");
  CHECK(num_keypad_click(KP_M, 3) == K_DONE);
  CHECK(strcmp(kp_buf, "1500000.") == 0);

  // 12 digits + KP_MINUS + KP_k stays bounded
  reset_host_state();
  strcpy(kp_buf, "123456789012");
  CHECK(num_keypad_click(KP_MINUS, 12) == K_CONTINUE);
  CHECK(strlen(kp_buf) == NUMINPUT_LEN);
  CHECK(num_keypad_click(KP_k, (int)strlen(kp_buf)) == K_DONE);
  CHECK(strlen(kp_buf) <= NUMINPUT_LEN + 1);

  // Negative control: pre-fix do..while(--scale) overruns canary on 12 digits + KP_k
  struct {
    char buf[NUMINPUT_LEN + 2];
    uint8_t canary[32];
  } neg;
  strcpy(neg.buf, "123456789012");
  memset(neg.canary, 0xA5, sizeof(neg.canary));
  int buggy_iters = num_keypad_scale_buggy(neg.buf, 12, KP_k, &neg.canary[0]);
  CHECK(buggy_iters >= 1 && neg.canary[0] != 0xA5);

  printf("PASS: SYN-06 keypad 12-digit unit shifts stay bounded (buggy negative control overran)\n");
}

// -------- Test 2: SYN-07 step_round & lever_frequency --------
static int step_round_buggy_probe(uint32_t v, uint32_t *out) {
  uint32_t nx, x = 1;
  int iters = 0;
  while ((nx = x * 10u) < v) {
    x = nx;
    if (++iters >= 1000)
      return -1;
  }
  if (x * 2u > v) *out = x;
  else if (x * 5u > v) *out = x * 2u;
  else *out = x * 5u;
  return iters;
}

static void test_syn07_lever_and_step_round(void) {
  CHECK(step_round(0u) == 1u);
  CHECK(step_round(1u) == 1u);
  CHECK(step_round(999u) == 500u);
  CHECK(step_round(1001u) == 1000u);
  CHECK(step_round(1000000001u) == 1000000000u);
  CHECK(step_round(1500000000u) == 1000000000u);
  CHECK(step_round(2000000000u) == 2000000000u);
  CHECK(step_round(3705032705u) == 2000000000u);
  CHECK(step_round(0xFFFFFFFFu) == 2000000000u);

  // Every 1 MHz multiple up to 2 GHz * 4 + 1 must terminate cleanly and stay <= FREQUENCY_MAX
  for (uint32_t mhz = 1u; mhz <= 2000u; mhz++) {
    uint64_t up_arg = (uint64_t)mhz * 1000000ull * 4ull + 1ull;
    freq_t r = step_round(up_arg <= 0xFFFFFFFFull ? (freq_t)up_arg : 0xFFFFFFFFu);
    CHECK(r >= 1u && r <= FREQUENCY_MAX);
    freq_t dn = step_round(mhz * 1000000u - 1u);
    CHECK(dn >= 1u && dn <= FREQUENCY_MAX);
  }

  // Real lever_frequency in center/span mode: span == 0, lever down must skip cleanly
  reset_host_state();
  lever_mode = LM_FREQ_1;
  set_sweep_frequency(ST_CENTER, 100000000u);
  set_sweep_frequency(ST_SPAN, 0u);
  CHECK(get_sweep_frequency(ST_SPAN) == 0u);
  last_button = BUTTON_DOWN;
  lever_frequency(EVT_DOWN);
  CHECK(get_sweep_frequency(ST_SPAN) == 0u);

  // Real lever_frequency up step: below, at, and above FREQUENCY_MAX/4 must not wrap
  const uint32_t up_cases[] = {100000000u, 200000000u, 400000000u,
                               FREQUENCY_MAX / 4u, FREQUENCY_MAX / 4u + 1u,
                               1034000000u, 1500000000u, FREQUENCY_MAX};
  const uint32_t max_valid_span = (FREQUENCY_MAX - FREQUENCY_MIN) & ~1u;
  const uint32_t up_want[]  = {200000000u, 500000000u, 1000000000u,
                               max_valid_span, max_valid_span,
                               max_valid_span, max_valid_span, max_valid_span};
  for (size_t i = 0; i < sizeof(up_cases) / sizeof(up_cases[0]); i++) {
    reset_host_state();
    lever_mode = LM_FREQ_1;
    set_sweep_frequency(ST_CENTER, 1000000000u);
    set_sweep_frequency(ST_SPAN, up_cases[i]);
    last_button = BUTTON_UP;
    lever_frequency(EVT_UP);
    CHECK(get_sweep_frequency(ST_SPAN) == up_want[i]);
  }

  // Non-span / var_freq overflow and underflow guards
  reset_host_state();
  lever_mode = LM_FREQ_0;
  set_sweep_frequency(ST_CENTER, 100000000u);
  set_sweep_frequency(ST_SPAN, 100000000u);
  var_freq = 0xFFFFFFFFu;
  last_button = BUTTON_UP;
  lever_frequency(EVT_UP);
  CHECK(get_sweep_frequency(ST_CENTER) == 100000000u);
  last_button = BUTTON_DOWN;
  lever_frequency(EVT_DOWN);
  CHECK(get_sweep_frequency(ST_CENTER) == 100000000u);

  // Negative controls: pre-fix loop hangs on 0xFFFFFFFF and 1034 MHz*4+1, wraps x*5 at 500 MHz*4+1
  uint32_t tmp = 0;
  CHECK(step_round_buggy_probe(0xFFFFFFFFu, &tmp) == -1);
  CHECK(step_round_buggy_probe(1034000000u * 4u + 1u, &tmp) == -1);
  CHECK(step_round_buggy_probe(500000000u * 4u + 1u, &tmp) >= 0 && tmp != FREQUENCY_MAX);
  CHECK(step_round_buggy_probe((uint32_t)(1200000000ull * 4ull + 1ull), &tmp) >= 0 && tmp < 1200000000u);

  printf("PASS: SYN-07 step_round & lever_frequency bounded with zero wrap/hang\n");
}

// -------- Test 3: SYN-08 config flags & apply_VNA_mode redraw --------
static void test_syn08_config_and_flip(void) {
  reset_host_state();

  const VNAShellCommand *cfg_cmd = NULL;
  for (const VNAShellCommand *scp = commands; scp->sc_name != NULL; scp++) {
    if (strcmp(scp->sc_name, "config") == 0) {
      cfg_cmd = scp;
      break;
    }
  }
  CHECK(cfg_cmd != NULL);
  CHECK((cfg_cmd->flags & CMD_WAIT_MUTEX) != 0);
  CHECK((cfg_cmd->flags & CMD_BREAK_SWEEP) != 0);
  CHECK((cfg_cmd->flags & CMD_RUN_IN_UI) == 0);

  // While sweep thread is inside ui_process() (SWEEP_UI_MODE), config must enqueue on mutex
  sweep_mode = SWEEP_ENABLE | SWEEP_UI_MODE;
  char cmdline[] = "config flip 1";
  VNAShell_executeLine(cmdline);
  CHECK(shell_function == cmd_config);
  CHECK(g_enqueue_calls == 1);
  CHECK(g_lcd_flip_calls == 0);
  CHECK(g_draw_all_calls == 0);

  // When sweep thread runs shell_function, apply_VNA_mode flips LCD, queues REDRAW_ALL, and calls draw_all() directly
  // so menu_draw(-1) after menu_invoke does not get wiped by a deferred Thread1 REDRAW_CLRSCR.
  shell_function(shell_nargs - 1, &shell_args[1]);
  shell_function = NULL;
  CHECK(g_lcd_flip_calls == 1);
  CHECK(g_lcd_last_flip == true);
  CHECK(g_draw_all_calls == 1);
  CHECK((g_redraw_mask_acc & REDRAW_ALL) == REDRAW_ALL);

  // Negative control: verify CMD_RUN_IN_UI during SWEEP_UI_MODE strips CMD_WAIT_MUTEX
  sweep_mode = SWEEP_ENABLE | SWEEP_UI_MODE;
  const VNAShellCommand *sweep_cmd = NULL;
  for (const VNAShellCommand *scp = commands; scp->sc_name != NULL; scp++) {
    if (strcmp(scp->sc_name, "sweep") == 0) {
      sweep_cmd = scp;
      break;
    }
  }
  CHECK(sweep_cmd != NULL && (sweep_cmd->flags & CMD_RUN_IN_UI) != 0);
  int prev_enqueue = g_enqueue_calls;
  char sweep_line[] = "sweep";
  VNAShell_executeLine(sweep_line);
  CHECK(g_enqueue_calls == prev_enqueue);

  printf("PASS: SYN-08 config drops CMD_RUN_IN_UI and apply_VNA_mode redraws on sweep thread\n");
}

// -------- Test 4: SYN-09 kernel lock pairing on all 3 sites --------
static void test_syn09_kernel_locks(void) {
  // Site 3: shell_reset_console with USB active (both USB and serial modes) & inactive
  for (int mode = 0; mode < 2; mode++) {
    reset_host_state();
    if (mode)
      config._vna_mode |= (1u << VNA_MODE_CONNECTION);
    else
      config._vna_mode &= ~(1u << VNA_MODE_CONNECTION);
    g_usb_driver_state = USB_ACTIVE;
    shell_reset_console();
    CHECK(g_sys_lock_depth == 0);
    CHECK(g_lock_violations == 0);
    CHECK(g_usb_state_calls == 1);
    CHECK(g_qreset_calls == 2);
    CHECK(g_reschedule_calls == 1);
    CHECK((mode ? g_sdu_disc_calls : g_sdu_cfg_calls) == 1);
  }
  reset_host_state();
  g_usb_driver_state = 0;
  shell_reset_console();
  CHECK(g_sys_lock_depth == 0);
  CHECK(g_lock_violations == 0);
  CHECK(g_qreset_calls == 2);
  CHECK(g_reschedule_calls == 1);
  CHECK(g_sdu_disc_calls == 0 && g_sdu_cfg_calls == 0);

  // Site 2: VNAShell_executeLine waiting on sweep thread mutex
  reset_host_state();
  char cmdline[] = "resume";
  VNAShell_executeLine(cmdline);
  CHECK(g_enqueue_calls == 1);
  CHECK(g_sys_lock_depth == 0);
  CHECK(g_lock_violations == 0);

  // Site 1: Thread1 dequeue + reschedule inside lock
  reset_host_state();
  sweep_mode = 0;
  shell_function = cmd_version;
  shell_nargs = 1;
  g_abort_thread1_on_draw = true;
  if (setjmp(g_thread1_jmp) == 0) {
    Thread1(NULL);
  }
  CHECK(g_dequeue_calls == 1);
  CHECK(g_reschedule_calls == 1);
  CHECK(g_sys_lock_depth == 0);
  CHECK(g_lock_violations == 0);

  // Negative control: calling I/S-class helpers unlocked triggers violation counter
  reset_host_state();
  osalThreadEnqueueTimeoutS(&shell_thread, TIME_INFINITE);
  qResetI(&SD1.oqueue);
  CHECK(g_lock_violations == 2);
  g_lock_violations = 0;

  printf("PASS: SYN-09 kernel lock wraps Thread1 wakeup, shell wait, and shell_reset_console\n");
}

// -------- Test 5: SYN-10 cmd_dump completes across all bandwidth settings --------
static void test_syn10_cmd_dump(void) {
  const uint16_t bws[] = {0u, 1u, 2u, 3u, 300u, 511u};
  const int expected_samples = 192;
  const int expected_cbs = expected_samples / AUDIO_SAMPLES_COUNT; // 4

  for (size_t b = 0; b < sizeof(bws) / sizeof(bws[0]); b++) {
    for (int sel = 0; sel < 2; sel++) {
      reset_host_state();
      config._bandwidth = bws[b];
      g_drive_i2s_in_wfi = true;
      g_sample_fill_base = (audio_sample_t)(100 * (int)(b + 1));

      char arg_sel[4];
      snprintf(arg_sel, sizeof(arg_sel), "%d", sel);
      char *argv_sel[1] = {arg_sel};
      cmd_dump(1, argv_sel);

      CHECK(dump_buffer == NULL);
      CHECK(dump_len == 0);
      CHECK(wait_count == 0);
      CHECK(g_i2s_callbacks == expected_cbs);
      CHECK(g_wfi_calls == expected_cbs);
      // Verify 192 integer tokens printed (with sign matching selected channel)
      const char *p = g_shell_out;
      int parsed = 0;
      while (*p) {
        while (*p == ' ' || *p == '\r' || *p == '\n') p++;
        if (!*p) break;
        char *end = NULL;
        long val = strtol(p, &end, 10);
        CHECK(end != p);
        long want = (sel == 1)
                      ? (long)(g_sample_fill_base + parsed)
                      : -(long)(g_sample_fill_base + parsed);
        CHECK(val == want);
        parsed++;
        p = end;
      }
      CHECK(parsed == expected_samples);
    }
  }

  reset_host_state();
  rf_i2c_failed = true;
  cmd_dump(0, NULL);
  CHECK(dump_buffer == NULL && dump_len == 0 && wait_count == 0);
  rf_i2c_failed = false;

  // Negative control: pre-fix wait_count = config._bandwidth + 2 leaves dump_len > 0 for bw=0,1
  const uint16_t buggy_bws[] = {0u, 1u};
  for (size_t b = 0; b < sizeof(buggy_bws) / sizeof(buggy_bws[0]); b++) {
    reset_host_state();
    config._bandwidth = buggy_bws[b];
    audio_sample_t buf[96 * 2];
    dump_buffer = buf;
    dump_len = ARRAY_COUNT(buf);
    ready_time = chVTGetSystemTimeX();
    wait_count = (uint16_t)(config._bandwidth + 2u);
    for (int k = 0; k < 8; k++) {
      bool tc = (k & 1) != 0;
      i2s_lld_serve_rx_interrupt(tc ? STM32_DMA_ISR_TCIF : STM32_DMA_ISR_HTIF);
    }
    CHECK(dump_len == (int16_t)(192 - (int)(buggy_bws[b] + 2u) * AUDIO_SAMPLES_COUNT));
    CHECK(dump_len > 0);
  }

  printf("PASS: SYN-10 cmd_dump captures 192 samples and exits for bw 0, 1, 2, 3, 300, 511\n");
}

int main(void) {
  int start = 14 + FONT_STR_WIDTH(5);
  CHECK(txt_keypad_click('W', 0) == K_CONTINUE && glyph_x == start);
  CHECK(txt_keypad_click('I', 1) == K_CONTINUE && glyph_x == start + 2 * FONT_GET_WIDTH('W'));
  CHECK(txt_keypad_click(S_LARROW[0], 2) == K_CONTINUE);
  CHECK(fill_x == glyph_x && fill_w == 2 * FONT_GET_WIDTH('I'));
  CHECK(txt_keypad_click(S_LARROW[0], 1) == K_CONTINUE);
  CHECK(fill_x == start && fill_w == 2 * FONT_GET_WIDTH('W') && glyph_count == 2);
  test_syn06_keypad();
  test_syn07_lever_and_step_round();
  test_syn08_config_and_flip();
  test_syn09_kernel_locks();
  test_syn10_cmd_dump();
  return 0;
}
