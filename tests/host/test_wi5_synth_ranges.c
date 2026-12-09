#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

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

#define _base_sequential_stream_methods \
  size_t (*write)(void *, const uint8_t *, size_t); \
  size_t (*read)(void *, uint8_t *, size_t); \
  msg_t (*put)(void *, uint8_t); \
  msg_t (*get)(void *);

void chThdSleepMicroseconds(uint32_t us);

#define main firmware_main
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wsign-compare"
#pragma GCC diagnostic ignored "-Wundef"
#include "../../common.c"
#include "../../nanovna.h"
// Redirect flash addresses into RAM buffers before including data_storage.c / main.c.
static config_t g_host_flash_config;
static uint8_t  g_host_flash_props[SAVEAREA_MAX * SAVE_PROP_CONFIG_SIZE];
#undef SAVE_CONFIG_ADDR
#undef SAVE_PROP_CONFIG_ADDR
#define SAVE_CONFIG_ADDR      ((uintptr_t)&g_host_flash_config)
#define SAVE_PROP_CONFIG_ADDR ((uintptr_t)g_host_flash_props)
#pragma GCC diagnostic ignored "-Wint-to-pointer-cast"
#include "../../data_storage.c"
#pragma GCC diagnostic ignored "-Wunused-variable"
#include "../../si5351.c"
#include "../../tlv320aic3204.c"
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
#pragma GCC diagnostic ignored "-Wunused-but-set-variable"
#include "../../plot.c"
#include "../../ui.c"
#pragma GCC diagnostic pop
#undef main

#define CHECK(cond) \
  do { \
    if (!(cond)) { \
      fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
      exit(1); \
    } \
  } while (0)

systime_t host_systime = 0;
GPIO_TypeDef host_gpioc;
RTC_TypeDef host_rtc;

const USBConfig usbcfg = {0};
USBDriver USBD1 = {0};
SerialUSBConfig serusbcfg = {&USBD1};
SerialUSBDriver SDU1 = {0, &serusbcfg, 0, 0};
SerialUSBDriver SD1 = {0, &serusbcfg, 0, 0};

pixel_t spi_buffer[SPI_BUFFER_SIZE];
pixel_t foreground_color = 0;
uint8_t touch_cal_status = 0;
uint16_t adc_vbat_value = 4000;
const uint8_t x5x7_bits[256 * 8] = {0};
const uint8_t x6x10_bits[256 * 10] = {0};

// Captured Si5351 register state over i2c_transfer()
static uint8_t  g_si_regs[256];
static uint32_t g_si_reg_writes[256];
static int      g_si_i2c_txns = 0;
static int      fail_addr = -1;
static unsigned failed_writes, codec_writes;
static uint8_t codec_page;
static systime_t codec_reset_time;
static bool codec_reset_pending;
static uint32_t first_timing, last_timing;
static unsigned timing_changes;

static void reset_si5351_capture(void) {
  memset(g_si_reg_writes, 0, sizeof(g_si_reg_writes));
  g_si_i2c_txns = 0;
}

bool i2c_transfer(uint8_t addr, const uint8_t *wdata, size_t wsize) {
  if (addr == fail_addr) {
    ++failed_writes;
    return false;
  }
  if (addr == AIC3204_ADDR) {
    ++codec_writes;
    if (codec_reset_pending) {
      CHECK((systime_t)(host_systime - codec_reset_time) >= MS2ST(1));
      codec_reset_pending = false;
    }
    if (wdata[0] == 0) codec_page = wdata[1];
    if (codec_page == 0 && wdata[0] == 1 && wdata[1] == 1) {
      codec_reset_pending = true;
      codec_reset_time = host_systime;
    }
  }
  if (addr == SI5351_I2C_ADDR && wsize >= 2) {
    uint8_t reg = wdata[0];
    g_si_i2c_txns++;
    for (size_t i = 1; i < wsize; i++) {
      uint8_t idx = (uint8_t)(reg + i - 1);
      g_si_regs[idx] = wdata[i];
      g_si_reg_writes[idx]++;
    }
  }
  return true;
}

static const char *g_snp_cursor = NULL;
static size_t g_snp_rem = 0;
static void set_mock_snp(const char *txt) {
  g_snp_cursor = txt;
  g_snp_rem = txt ? strlen(txt) : 0;
}

int chvprintf(BaseSequentialStream *chp, const char *fmt, va_list ap) { (void)chp; (void)fmt; (void)ap; return 0; }
int chvprintf_lcd(BaseSequentialStream *chp, const char *fmt, va_list ap) { return chvprintf(chp, fmt, ap); }
int chsnprintf(char *str, size_t size, const char *fmt, ...) {
  va_list ap; va_start(ap, fmt); int n = vsnprintf(str, size, fmt, ap); va_end(ap); return n;
}
int plot_printf(char *str, int size, const char *fmt, ...) {
  va_list ap; va_start(ap, fmt); int n = vsnprintf(str, (size_t)size, fmt, ap); va_end(ap); return n;
}
int plot_printf_dot(char *str, int size, const char *fmt, ...) {
  va_list ap; va_start(ap, fmt); int n = vsnprintf(str, (size_t)size, fmt, ap); va_end(ap); return n;
}
void generate_DSP_Table(int32_t offset) { (void)offset; }
void chThdSleepMicroseconds(uint32_t us) { (void)us; }
void palSetPadMode(GPIO_TypeDef *p, int b, uint32_t m) { (void)p; (void)b; (void)m; }
void startTimer(TIM_TypeDef *t, uint32_t p) { (void)t; (void)p; }
void initI2S(void *b, uint16_t c) { (void)b; (void)c; }
void initPal(void) {}
void initTimers(void) {}
void extStart(void) {}
void ext_channel_enable(uint16_t c, uint16_t m) { (void)c; (void)m; }
void adc_init(void) {}
uint16_t adc_single_read(uint32_t ch) { (void)ch; return 0; }
void adc_start_analog_watchdog(void) {}
void adc_stop_analog_watchdog(void) {}
int16_t adc_vbat_read(void) { return 4000; }
void i2c_set_timings(uint32_t t) {
  if (timing_changes++ == 0) first_timing = t;
  last_timing = t;
}
void i2c_start(void) {}
void rtc_init(void) {}
uint32_t rtc_get_FAT(void) { return 0; }
float rtc_get_cal(void) { return 0.0f; }
void rtc_set_cal(float ppm) { (void)ppm; }
uint32_t rtc_get_tr_bin(void) { return 0; }
uint32_t rtc_get_dr_bin(void) { return 0; }
void rtc_set_time(uint32_t dr, uint32_t tr) { (void)dr; (void)tr; }

int flash_erase_pages(uint32_t addr, uint32_t sz) {
  (void)addr;
  (void)sz;
  return 0;
}
int flash_program_half_word_buffer(uint16_t *dst, uint16_t *data, uint16_t size) {
  memcpy(dst, data, size);
  return 0;
}

void vna_fft(float *d, int l, int dir) { (void)d; (void)l; (void)dir; }
void vna_sincosf(float angle, float *s, float *c) {
  float rad = angle * 6.283185307179586f;
  *s = sinf(rad); *c = cosf(rad);
}
float vna_expf(float x) { return expf(x); }
float vna_logf(float x) { return logf(x); }
float vna_log10f_x_10(float x) { return 10.0f * log10f(x); }
float vna_atan2f_deg(float y, float x) { return atan2f(y, x) * (180.0f / 3.14159265358979323846f); }
float vna_sqrtf(float x) { return sqrtf(x); }
float vna_cbrtf(float x) { return cbrtf(x); }
void fft(float array[][2], const uint8_t dir) { (void)array; (void)dir; }
void calculate_gamma(float *g) { g[0] = 0.0f; g[1] = 0.0f; }
void fetch_amplitude(float *g) { calculate_gamma(g); }
void fetch_amplitude_ref(float *g) { calculate_gamma(g); }
void reset_dsp_accumerator(void) {}
void dsp_process(audio_sample_t *c, size_t l) { (void)c; (void)l; }

void lcd_init(void) {}
void lcd_clear_screen(void) {}
void lcd_fill(int x, int y, int w, int h) { (void)x; (void)y; (void)w; (void)h; }
void lcd_bulk(int x, int y, int w, int h) { (void)x; (void)y; (void)w; (void)h; }
void (lcd_bulk_continue)(int x, int y, int w, int h) { (void)x; (void)y; (void)w; (void)h; }
pixel_t *(lcd_get_cell_buffer)(void) { return spi_buffer; }
void lcd_bulk_finish(void) {}
void lcd_line(int x0, int y0, int x1, int y1) { (void)x0; (void)y0; (void)x1; (void)y1; }
void lcd_blitBitmap(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint8_t *b) {
  (void)x; (void)y; (void)w; (void)h; (void)b;
}
int lcd_drawchar_size(uint8_t ch, int x, int y, uint8_t s) { (void)ch; (void)x; (void)y; (void)s; return 0; }
void lcd_drawfont(uint8_t ch, int x, int y) { (void)ch; (void)x; (void)y; }
void lcd_drawstring_size(const char *s, int x, int y, uint8_t sz) { (void)s; (void)x; (void)y; (void)sz; }
int lcd_printf(int x, int y, const char *fmt, ...) { (void)x; (void)y; (void)fmt; return 0; }
void lcd_read_memory(int x, int y, int w, int h, uint16_t *out) { (void)x; (void)y; (void)w; (void)h; (void)out; }
void lcd_set_background(uint16_t bg) { (void)bg; }
void lcd_set_colors(uint16_t fg, uint16_t bg) { (void)fg; (void)bg; }
void lcd_set_foreground(uint16_t fg) { (void)fg; }
void lcd_set_font(int t) { (void)t; }
void lcd_set_flip(bool f) { (void)f; }

DSTATUS disk_initialize(BYTE pdrv) { (void)pdrv; return 0; }
FRESULT f_mount(FATFS *fs, const TCHAR *path, BYTE opt) { (void)fs; (void)path; (void)opt; return FR_OK; }
FRESULT f_open(FIL *fp, const TCHAR *path, BYTE mode) { (void)fp; (void)path; (void)mode; return FR_NO_FILE; }
FRESULT f_read(FIL *fp, void *buff, UINT btr, UINT *br) {
  (void)fp;
  if (!g_snp_cursor || g_snp_rem == 0) {
    if (br) *br = 0;
    return FR_OK;
  }
  size_t n = btr < g_snp_rem ? btr : g_snp_rem;
  memcpy(buff, g_snp_cursor, n);
  g_snp_cursor += n;
  g_snp_rem -= n;
  if (br) *br = (UINT)n;
  return FR_OK;
}
FRESULT f_write(FIL *fp, const void *b, UINT btw, UINT *bw) { (void)fp; (void)b; (void)btw; if (bw) *bw = 0; return FR_OK; }
FRESULT f_close(FIL *fp) { (void)fp; return FR_OK; }
FRESULT f_lseek(FIL *fp, FSIZE_t ofs) { (void)fp; (void)ofs; return FR_OK; }
FRESULT f_opendir(DIR *dp, const TCHAR *p) { (void)dp; (void)p; return FR_NO_PATH; }
FRESULT f_closedir(DIR *dp) { (void)dp; return FR_OK; }
FRESULT f_readdir(DIR *dp, FILINFO *fno) { (void)dp; (void)fno; return FR_NO_FILE; }
FRESULT f_findnext(DIR *dp, FILINFO *fno) { (void)dp; (void)fno; return FR_NO_FILE; }
FRESULT f_unlink(const TCHAR *p) { (void)p; return FR_OK; }

void host_wfi_hook(void) { if (wait_count) wait_count = 0; }

static void reset_host_state(void) {
  memset(&g_host_flash_config, 0xFF, sizeof(g_host_flash_config));
  memset(g_host_flash_props, 0xFF, sizeof(g_host_flash_props));
  memset(g_si_regs, 0, sizeof(g_si_regs));
  reset_si5351_capture();
  config._harmonic_freq_threshold = FREQUENCY_THRESHOLD;
  config._xtal_freq = XTALFREQ;
  config._band_mode = 0;
  config._vna_mode = 0;
  load_default_properties();
  shell_stream = (BaseSequentialStream *)&SDU1;
  lastsaveid = NO_SAVE_SLOT;
  redraw_request = 0;
  set_mock_snp(NULL);
}

static void test_syn17_band_mode_cache_reset(void) {
  reset_host_state();
  config._band_mode = 0; // H4_SI5351
  si5351_init();

  // Drive to 150 MHz on mode 0, settling current_band / current_freq / clk_cache
  si5351_set_frequency(150000000u, SI5351_CLK_DRIVE_STRENGTH_AUTO);
  CHECK(current_freq == 150000000u);
  CHECK(current_band != 0);

  // Switch band table at the exact same frequency
  reset_si5351_capture();
  si5351_set_band_mode(2); // 37H_SJWCH5351
  CHECK(current_band == 0);
  CHECK(current_freq == 0);
  CHECK(clk_cache[0] == 0 && clk_cache[1] == 0 && clk_cache[2] == 0);

  si5351_set_frequency(150000000u, SI5351_CLK_DRIVE_STRENGTH_AUTO);
  CHECK(g_si_i2c_txns > 0);
  CHECK(g_si_reg_writes[SI5351_REG_42_MULTISYNTH0] > 0);
  CHECK(g_si_reg_writes[SI5351_REG_50_MULTISYNTH1] > 0);
  CHECK(g_si_reg_writes[SI5351_REG_16_CLK0_CONTROL] > 0);
  CHECK(g_si_reg_writes[SI5351_REG_17_CLK1_CONTROL] > 0);

  // Out-of-range mode index guards cleanly to mode 0 and resets cache
  si5351_set_band_mode(99);
  CHECK(band_s == band_strategy_H4_SI5351);
  CHECK(current_band == 0 && current_freq == 0);
}

static void test_syn18_fixed_mult_rewrites(void) {
  reset_host_state();
  config._band_mode = 0; // H4_SI5351
  si5351_init();

  // A: Transition FIXED_PLL (band 1, div=8) -> FIXED_MULT (band 3, div=8).
  // Even though div == 8 on both, mode changed and FREQ_CHANNEL PLL/MS must rewrite.
  si5351_set_frequency(10000u, SI5351_CLK_DRIVE_STRENGTH_AUTO);
  CHECK(band_s[current_band].mode == SI5351_FIXED_PLL);
  CHECK(band_s[current_band].div == 8);

  reset_si5351_capture();
  si5351_set_frequency(110000000u, SI5351_CLK_DRIVE_STRENGTH_AUTO);
  CHECK(band_s[current_band].mode == SI5351_FIXED_MULT);
  CHECK(band_s[current_band].div == 8);
  CHECK(g_si_reg_writes[SI5351_REG_42_MULTISYNTH0] > 0);
  CHECK(g_si_reg_writes[SI5351_REG_50_MULTISYNTH1] > 0);
  CHECK(g_si_reg_writes[SI5351_REG_16_CLK0_CONTROL] > 0);
  CHECK(g_si_reg_writes[SI5351_REG_17_CLK1_CONTROL] > 0);
  CHECK((g_si_regs[SI5351_REG_17_CLK1_CONTROL] & SI5351_CLK_PLL_SELECT_B) != 0);
  CHECK((g_si_regs[SI5351_REG_17_CLK1_CONTROL] & SI5351_CLK_INTEGER_MODE) != 0);

  // B: FIXED_MULT -> FIXED_MULT with same div=4 (band 7 -> 8), only pow 4MA -> 8MA changes.
  si5351_set_frequency(500000000u, SI5351_CLK_DRIVE_STRENGTH_AUTO);
  CHECK(current_band == 7 && band_s[current_band].div == 4);
  CHECK((g_si_regs[SI5351_REG_17_CLK1_CONTROL] & 0x03u) == SI5351_CLK_DRIVE_STRENGTH_4MA);

  reset_si5351_capture();
  si5351_set_frequency(700000000u, SI5351_CLK_DRIVE_STRENGTH_AUTO);
  CHECK(current_band == 8 && band_s[current_band].div == 4);
  CHECK(g_si_reg_writes[SI5351_REG_17_CLK1_CONTROL] > 0);
  CHECK((g_si_regs[SI5351_REG_17_CLK1_CONTROL] & 0x03u) == SI5351_CLK_DRIVE_STRENGTH_8MA);

  // C: FIXED_MULT -> FIXED_MULT with same div=4 (band 8 -> 9), only opow 4MA -> 6MA changes.
  reset_si5351_capture();
  si5351_set_frequency(1000000000u, SI5351_CLK_DRIVE_STRENGTH_AUTO);
  CHECK(current_band == 9 && band_s[current_band].div == 4);
  CHECK(g_si_reg_writes[SI5351_REG_16_CLK0_CONTROL] > 0);
  CHECK((g_si_regs[SI5351_REG_16_CLK0_CONTROL] & 0x03u) == SI5351_CLK_DRIVE_STRENGTH_6MA);

  // D: Mode 2 (37H_SJWCH5351), same div=4 (band 6 -> 7): both pow and opow change 6MA -> 8MA.
  si5351_set_band_mode(2);
  si5351_set_frequency(1400000000u, SI5351_CLK_DRIVE_STRENGTH_AUTO);
  CHECK(current_band == 6 && band_s[current_band].div == 4);
  CHECK((g_si_regs[SI5351_REG_16_CLK0_CONTROL] & 0x03u) == SI5351_CLK_DRIVE_STRENGTH_6MA);
  CHECK((g_si_regs[SI5351_REG_17_CLK1_CONTROL] & 0x03u) == SI5351_CLK_DRIVE_STRENGTH_6MA);
  reset_si5351_capture();
  si5351_set_frequency(1600000000u, SI5351_CLK_DRIVE_STRENGTH_AUTO);
  CHECK(current_band == 7 && band_s[current_band].div == 4);
  CHECK(g_si_reg_writes[SI5351_REG_16_CLK0_CONTROL] > 0);
  CHECK(g_si_reg_writes[SI5351_REG_17_CLK1_CONTROL] > 0);
  CHECK((g_si_regs[SI5351_REG_16_CLK0_CONTROL] & 0x03u) == SI5351_CLK_DRIVE_STRENGTH_8MA);
  CHECK((g_si_regs[SI5351_REG_17_CLK1_CONTROL] & 0x03u) == SI5351_CLK_DRIVE_STRENGTH_8MA);

  // E: Reviewer SYN-18 mode-switch case (n04): Mode 2 (37H), fixed 2MA drive,
  // 20 kHz (band 1, FIXED_PLL, pll_n=6, pow=6MA) -> 500 MHz (band 4, FIXED_MULT, div=6, pow=6MA).
  // Equal div and equal pow means ONLY mode != SI5351_FIXED_MULT triggers MS1 + CLK1->PLLB.
  si5351_set_band_mode(2);
  si5351_set_frequency(20000u, SI5351_CLK_DRIVE_STRENGTH_2MA);
  CHECK(current_band == 1 && band_s[current_band].mode == SI5351_FIXED_PLL && band_s[current_band].div == 6);
  CHECK((g_si_regs[SI5351_REG_17_CLK1_CONTROL] & SI5351_CLK_PLL_SELECT_B) == 0);
  reset_si5351_capture();
  si5351_set_frequency(500000000u, SI5351_CLK_DRIVE_STRENGTH_2MA);
  CHECK(current_band == 4 && band_s[current_band].mode == SI5351_FIXED_MULT && band_s[current_band].div == 6);
  CHECK(g_si_reg_writes[SI5351_REG_50_MULTISYNTH1] > 0);
  CHECK(g_si_reg_writes[SI5351_REG_17_CLK1_CONTROL] > 0);
  CHECK(g_si_regs[SI5351_REG_17_CLK1_CONTROL] == 0x6cu);
}

static void test_syn19_band_bounds(void) {
  static const uint32_t expected_max_idx[3] = {
    ARRAY_COUNT(band_strategy_H4_SI5351) - 1u,
    ARRAY_COUNT(band_strategy_36H_MS5351) - 1u,
    ARRAY_COUNT(band_strategy_37H_SJWCH5351) - 1u,
  };
  static const uint32_t thresholds[] = {
    1000000u, HARMONIC_THRESHOLD_MIN, FREQUENCY_THRESHOLD, HARMONIC_THRESHOLD_MAX, 500000000u
  };
  static const uint32_t freqs[] = {
    1u, 32000u, 1000000u, 100000000u, 300000000u, 600000000u,
    1200000000u, FREQUENCY_MAX, 3900000000u, 4294967295u
  };
  reset_host_state();
  for (uint16_t mode = 0; mode < 3; mode++) {
    si5351_set_band_mode(mode);
    for (size_t ti = 0; ti < ARRAY_COUNT(thresholds); ti++) {
      config._harmonic_freq_threshold = thresholds[ti];
      uint32_t prev = 0;
      for (size_t fi = 0; fi < ARRAY_COUNT(freqs); fi++) {
        uint32_t lvl = si5351_get_harmonic_lvl(freqs[fi]);
        CHECK(lvl <= expected_max_idx[mode]);
        if (thresholds[ti] >= HARMONIC_THRESHOLD_MIN && thresholds[ti] <= HARMONIC_THRESHOLD_MAX)
          CHECK(lvl >= prev);
        prev = lvl;
      }
      if ((uint64_t)9 * thresholds[ti] < (uint64_t)UINT32_MAX)
        CHECK(si5351_get_harmonic_lvl(UINT32_MAX) == expected_max_idx[mode]);
      else
        CHECK(si5351_get_harmonic_lvl(UINT32_MAX) == expected_max_idx[mode] - 1u);
    }
  }
}

static void test_syn19_threshold_clamping(void) {
  reset_host_state();
  const struct {
    const char *arg;
    uint32_t    want;
  } cases[] = {
    { "0",          HARMONIC_THRESHOLD_MIN },
    { "1",          HARMONIC_THRESHOLD_MIN },
    { "259999999",  HARMONIC_THRESHOLD_MIN },
    { "260000000",  HARMONIC_THRESHOLD_MIN },
    { "290000110",  290000110u },
    { "300000110",  HARMONIC_THRESHOLD_MAX },
    { "300000111",  HARMONIC_THRESHOLD_MAX },
    { "340000000",  HARMONIC_THRESHOLD_MAX },
    { "4000000000", HARMONIC_THRESHOLD_MAX },
  };
  for (size_t i = 0; i < ARRAY_COUNT(cases); i++) {
    char arg_buf[32];
    char *argv[1] = { arg_buf };
    snprintf(arg_buf, sizeof(arg_buf), "%s", cases[i].arg);
    cmd_threshold(1, argv);
    CHECK(config._harmonic_freq_threshold == cases[i].want);

    snprintf(kp_buf, sizeof(kp_buf), "%s", cases[i].arg);
    input_harmonic(0, NULL);
    CHECK(config._harmonic_freq_threshold == cases[i].want);
    button_t btn;
    memset(&btn, 0, sizeof(btn));
    input_harmonic(0, &btn);
    CHECK(btn.p1.u == cases[i].want);
  }

  // Flash config_recall() also clamps out-of-range thresholds
  config._harmonic_freq_threshold = 50000000u;
  config_save();
  config._harmonic_freq_threshold = FREQUENCY_THRESHOLD;
  CHECK(config_recall() == 0);
  CHECK(config._harmonic_freq_threshold == HARMONIC_THRESHOLD_MIN);

  config._harmonic_freq_threshold = 900000000u;
  config_save();
  CHECK(config_recall() == 0);
  CHECK(config._harmonic_freq_threshold == HARMONIC_THRESHOLD_MAX);
}

static void test_syn19_sweep_frequency_clamps(void) {
  reset_host_state();

  // ST_STEP 32-bit overflow: 50e6 * 100 = 5e9 > UINT32_MAX (used to wrap to ~705 MHz)
  sweep_points = 101;
  FREQ_STARTSTOP();
  frequency0 = 100000000u;
  frequency1 = 200000000u;
  set_sweep_frequency(ST_STEP, 50000000u);
  CHECK(frequency1 == FREQUENCY_MAX);
  CHECK(frequency0 == 100000000u);

  // ST_STEP overflow in center/span mode
  FREQ_CENTERSPAN();
  frequency0 = 900000000u;
  frequency1 = 1100000000u;
  set_sweep_frequency(ST_STEP, 50000000u);
  CHECK(frequency0 >= FREQUENCY_MIN);
  CHECK(frequency1 <= FREQUENCY_MAX);
  CHECK(frequency1 == FREQUENCY_MAX || frequency0 == FREQUENCY_MIN);

  // ST_STEP in start/stop where step * (points - 1) fits 32-bit, + frequency0 exceeds FREQUENCY_MAX
  FREQ_STARTSTOP();
  frequency0 = 500000000u;
  frequency1 = 600000000u;
  set_sweep_frequency(ST_STEP, 18000000u); // 1.8e9 + 0.5e9 = 2.3e9 -> 2.0e9
  CHECK(frequency1 == FREQUENCY_MAX);

  // ST_SPAN at FREQUENCY_MAX / > FREQUENCY_MAX must not push frequency0 below FREQUENCY_MIN
  frequency0 = 1000000000u;
  frequency1 = 1000000000u;
  set_sweep_frequency(ST_SPAN, FREQUENCY_MAX);
  CHECK(frequency0 >= FREQUENCY_MIN);
  CHECK(frequency1 <= FREQUENCY_MAX);
  CHECK(frequency1 >= frequency0);

  set_sweep_frequency(ST_SPAN, 3500000000u);
  CHECK(frequency0 >= FREQUENCY_MIN);
  CHECK(frequency1 <= FREQUENCY_MAX);

  // ST_CENTER with corrupted frequency1 < frequency0 must not underflow span
  frequency0 = 500000000u;
  frequency1 = 100000000u;
  set_sweep_frequency(ST_CENTER, FREQUENCY_MIN);
  CHECK(frequency0 == FREQUENCY_MIN);
  CHECK(frequency1 == FREQUENCY_MIN);
}

static void test_syn19_sweep_points_clamps_and_guards(void) {
  reset_host_state();

  // 1a) caldata_recall() rejects out-of-range _sweep_points (-1) and preserves SRAM state
  const uint16_t invalid_pts[] = { 0u, 1u, 20u, 102u, 255u, 511u };
  for (size_t i = 0; i < ARRAY_COUNT(invalid_pts); i++) {
    current_props._sweep_points = invalid_pts[i];
    caldata_save(0);
    checksum_ok = 0;
    current_props._sweep_points = 51u;
    frequency0 = 12345678u;
    frequency1 = 87654321u;
    CHECK(caldata_recall(0) == -1);
    CHECK(sweep_points == 51u);
    CHECK(frequency0 == 12345678u && frequency1 == 87654321u);
  }

  // 1b) Valid caldata slot + load_settings() backup point-count clamping
  config._vna_mode |= (1u << VNA_MODE_BACKUP);
  config_save();
  current_props._sweep_points = 51u;
  caldata_save(0);

  const uint16_t bk_cases[][2] = {
    { 0u,   SWEEP_POINTS_MIN },
    { 1u,   SWEEP_POINTS_MIN },
    { 20u,  SWEEP_POINTS_MIN },
    { 51u,  51u },
    { 101u, SWEEP_POINTS_MAX },
    { 255u, SWEEP_POINTS_MAX },
    { 511u, SWEEP_POINTS_MAX },
  };
  for (size_t i = 0; i < ARRAY_COUNT(bk_cases); i++) {
    backup_0 bk = { .points = bk_cases[i][0], .id = 0, .bw = 1 };
    set_backup_data32(0, bk.v);
    set_backup_data32(1, 50000u);
    set_backup_data32(2, 900000000u);
    set_backup_data32(3, 0u);
    sweep_points = 51u;
    load_settings();
    CHECK(sweep_points == bk_cases[i][1]);
  }

  // 2) load_snp() rejects < SWEEP_POINTS_MIN without altering sweep/props state
  reset_host_state();
  sweep_points = 51u;
  frequency0 = 50000000u;
  frequency1 = 150000000u;
  sweep_mode = SWEEP_ENABLE;
  measured[0][0][0] = 0.75f; measured[0][0][1] = -0.125f;
  measured[0][1][0] = 99.0f; measured[0][1][1] = -99.0f;
  set_mock_snp("# Hz S RI R 50\r\n10000000 0.25 -0.5\r\n");
  FIL f; FILINFO fno;
  memset(&f, 0, sizeof(f));
  memset(&fno, 0, sizeof(fno));
  const char *err = load_snp(&f, &fno, FMT_S1P_FILE);
  CHECK(err != NULL);
  CHECK(sweep_points == 51u);
  CHECK(frequency0 == 50000000u && frequency1 == 150000000u);
  CHECK((sweep_mode & SWEEP_ENABLE) != 0);
  CHECK(fabsf(measured[0][0][0] - 0.75f) < 1e-6f);
  CHECK(fabsf(measured[0][1][0] - 99.0f) < 1e-6f);

  // Also reject 0-point file cleanly
  set_mock_snp("# Hz S RI R 50\r\n");
  CHECK(load_snp(&f, &fno, FMT_S1P_FILE) != NULL);
  CHECK(sweep_points == 51u);
}

static void test_syn19_divzero_guards(void) {
  reset_host_state();
  frequency0 = 100000000u;
  frequency1 = 200000000u;
  trace[0].enabled = 1;
  trace[0].type = TRC_LOGMAG;
  trace[0].channel = 0;

  // sweep_points == 1 and sweep_points == 0 across all 4 call sites under UBSan
  const uint16_t degenerate_pts[] = { 1u, 0u };
  for (size_t i = 0; i < ARRAY_COUNT(degenerate_pts); i++) {
    sweep_points = degenerate_pts[i];

    plot_debug_data(0, 1, 25);
    CHECK(trace_index[TRACES_MAX][1].x == CELLOFFSETX);

    trace_index[0][0].x = 777;
    trace_into_index(0);
    if (sweep_points == 0)
      CHECK(trace_index[0][0].x == 777);
    else
      CHECK(trace_index[0][0].x == CELLOFFSETX);

    float val = -1.0f;
    CHECK(!measure_get_value(0, 150000000u, &val));

    button_t btn;
    memset(&btn, 0, sizeof(btn));
    btn.p1.f = -1.0f;
    input_freq(ST_STEP, &btn);
    CHECK(btn.p1.f == 0.0f);
  }

  // measure_get_value with sweep_points == 2 and with zero span
  sweep_points = 2u;
  float val = -1.0f;
  CHECK(!measure_get_value(0, 150000000u, &val));
  sweep_points = 21u;
  frequency0 = 150000000u;
  frequency1 = 150000000u;
  CHECK(!measure_get_value(0, 150000000u, &val));
}

static void test_rf_programming_failure(void) {
  reset_host_state();
  fail_addr = SI5351_I2C_ADDR;
  si5351_init();
  CHECK(rf_i2c_failed && current_freq == 0 && failed_writes == 1);
  // The codec clock is not established. Do not continue the failed sequence.
  tlv320aic3204_init();
  CHECK(codec_writes == 0 && failed_writes == 1);
  fail_addr = -1;
  thread1_loop_step(); // no DMA interrupt is required to retry I2C
  CHECK(!rf_i2c_failed && codec_writes > 10 && current_freq == XTALFREQ);
  CHECK(codec_page == 1 && !codec_reset_pending);
  CHECK(timing_changes == 2 && first_timing == STM32_I2C_INIT_T && last_timing == STM32_I2C_TIMINGR);
  CHECK(si5351_set_frequency(XTALFREQ, 0) >= 0);
  fail_addr = AIC3204_ADDR;
  tlv320aic3204_select(1);
  CHECK(si5351_set_frequency(XTALFREQ, 0) < 0 && !si5351_get_frequency());
  fail_addr = -1;
  thread1_loop_step();

  fail_addr = AIC3204_ADDR;
  CHECK(si5351_set_frequency(700000000, SI5351_CLK_DRIVE_STRENGTH_AUTO) < 0);
  CHECK(rf_i2c_failed && !current_freq && !current_band && failed_writes == 3);
  thread1_loop_step();
  CHECK(rf_i2c_failed && failed_writes == 4); // codec initialization failed
  fail_addr = -1;
  thread1_loop_step();
  CHECK(!rf_i2c_failed);
  CHECK(si5351_set_frequency(700000000, SI5351_CLK_DRIVE_STRENGTH_AUTO) >= 0);
  CHECK(current_freq == 700000000 && current_band);
  recovery_grid = RECOVERY_IDLE;
}

static void test_paused_generator_i2c_recovery(void) {
  reset_host_state();
  update_frequencies();
  for (unsigned m = 0; m < MARKERS_MAX; ++m) markers[m].enabled = false;
  rf_i2c_failed = false;
  recovery_grid = RECOVERY_IDLE;
  fail_addr = -1;
  si5351_init();
  current_props._power = 1;
  char *freq_args[] = {"40000000"};
  cmd_freq(1, freq_args);
  CHECK(!(sweep_mode & SWEEP_ENABLE) && si5351_get_frequency() == 40000000);

  fail_addr = SI5351_I2C_ADDR;
  set_power(3); // requested power is recorded although the hardware rejected it
  CHECK(rf_i2c_failed && current_props._power == 3 && !si5351_get_frequency());
  fail_addr = -1;
  thread1_loop_step();
  CHECK(!rf_i2c_failed && recovery_grid == RECOVERY_VERIFY_DMA);
  CHECK(si5351_get_frequency() == 40000000 && current_power == 3);
  CHECK((g_si_regs[SI5351_REG_17_CLK1_CONTROL] & 3) == 3);
  i2s_lld_serve_rx_interrupt(STM32_DMA_ISR_HTIF);
  thread1_loop_step();
  CHECK(recovery_grid == RECOVERY_IDLE && si5351_get_frequency() == 40000000);
  reset_si5351_capture();
  set_power(3); // hardware is now confirmed, the identical request may be cached
  CHECK(!rf_i2c_failed && g_si_i2c_txns == 0);
  // A failed request for a new frequency must replay that value, not XTALFREQ
  // or the previous successful output.
  freq_args[0] = "50000000";
  fail_addr = SI5351_I2C_ADDR;
  cmd_freq(1, freq_args);
  CHECK(rf_i2c_failed && !si5351_get_frequency());
  fail_addr = -1;
  thread1_loop_step();
  CHECK(!rf_i2c_failed && si5351_get_frequency() == 50000000 && current_power == 3);
  recovery_grid = RECOVERY_IDLE;
}

int main(void) {
  test_rf_programming_failure();
  test_paused_generator_i2c_recovery();
  test_syn17_band_mode_cache_reset();
  test_syn18_fixed_mult_rewrites();
  test_syn19_band_bounds();
  test_syn19_threshold_clamping();
  test_syn19_sweep_frequency_clamps();
  test_syn19_sweep_points_clamps_and_guards();
  test_syn19_divzero_guards();
  printf("test_wi5_synth_ranges: all checks passed\n");
  return 0;
}
