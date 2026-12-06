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

typedef struct {
  _base_sequential_stream_methods
} HostStreamVMT;

typedef struct {
  const HostStreamVMT *vmt;
} HostStream;

static inline msg_t streamPut(void *ip, uint8_t b) {
  HostStream *s = (HostStream *)ip;
  return (s && s->vmt && s->vmt->put) ? s->vmt->put(ip, b) : MSG_OK;
}

#define main firmware_main
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wsign-compare"
#pragma GCC diagnostic ignored "-Wundef"
#include "../../common.c"
#define CHPRINTF_USE_FLOAT TRUE
#include "../../chprintf.c"
static config_t g_host_flash_config;
static uint8_t  g_host_flash_props[SAVEAREA_MAX * SAVE_PROP_CONFIG_SIZE];
#undef SAVE_CONFIG_ADDR
#undef SAVE_PROP_CONFIG_ADDR
#define SAVE_CONFIG_ADDR      ((uintptr_t)&g_host_flash_config)
#define SAVE_PROP_CONFIG_ADDR ((uintptr_t)g_host_flash_props)
#include "../../dsp.c"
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

static char g_shell_out[8192];
static size_t g_shell_out_len = 0;

static msg_t host_shell_put(void *ip, uint8_t b) {
  (void)ip;
  if (g_shell_out_len + 1 < sizeof(g_shell_out)) {
    g_shell_out[g_shell_out_len++] = (char)b;
    g_shell_out[g_shell_out_len] = '\0';
  }
  return MSG_OK;
}
static const HostStreamVMT g_host_shell_vmt = {
  NULL, NULL, host_shell_put, NULL
};
static HostStream g_host_shell_stream = { &g_host_shell_vmt };

int chsnprintf(char *str, size_t size, const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(str, size, fmt, ap);
  va_end(ap);
  return n;
}

static bool g_inject_cal_sample = false;
static float g_mock_s11[2] = {0.0f, 0.0f};
static float g_mock_s21[2] = {0.0f, 0.0f};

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
void i2c_set_timings(uint32_t t) { (void)t; }
void i2c_start(void) {}
void tlv320aic3204_init(void) {}
void si5351_init(void) {}
void si5351_set_band_mode(uint16_t m) { (void)m; }
int si5351_set_frequency(uint32_t f, uint8_t p) { (void)f; (void)p; return 0; }
void si5351_set_frequency_offset(int32_t o) { (void)o; }
void si5351_set_power(uint8_t p) { (void)p; }
void si5351_set_tcxo(uint32_t x) { (void)x; }
uint32_t si5351_get_harmonic_lvl(uint32_t f) { (void)f; return 0; }

static uint8_t g_current_chan = 0;
void tlv320aic3204_select(uint8_t c) { g_current_chan = c; }
void rtc_init(void) {}
uint32_t rtc_get_FAT(void) { return 0; }
float rtc_get_cal(void) { return 0.0f; }
void rtc_set_cal(float ppm) { (void)ppm; }
uint32_t rtc_get_tr_bin(void) { return 0; }
uint32_t rtc_get_dr_bin(void) { return 0; }
void rtc_set_time(uint32_t dr, uint32_t tr) { (void)dr; (void)tr; }
int flash_erase_pages(uint32_t addr, uint32_t sz) { (void)addr; (void)sz; return 0; }
int flash_program_half_word_buffer(uint16_t *d, uint16_t *s, uint16_t sz) { memcpy(d, s, sz); return 0; }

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

void lcd_init(void) {}
void lcd_clear_screen(void) {}
void lcd_fill(int x, int y, int w, int h) { (void)x; (void)y; (void)w; (void)h; }
void lcd_bulk(int x, int y, int w, int h) { (void)x; (void)y; (void)w; (void)h; }
void (lcd_bulk_continue)(int x, int y, int w, int h) { (void)x; (void)y; (void)w; (void)h; }
pixel_t *(lcd_get_cell_buffer)(void) { return spi_buffer; }
void lcd_bulk_finish(void) {}
void lcd_line(int x0, int y0, int x1, int y1) { (void)x0; (void)y0; (void)x1; (void)y1; }
void lcd_blitBitmap(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint8_t *b) { (void)x; (void)y; (void)w; (void)h; (void)b; }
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
FRESULT f_read(FIL *fp, void *buff, UINT btr, UINT *br) { (void)fp; (void)buff; (void)btr; if (br) *br = 0; return FR_OK; }
FRESULT f_write(FIL *fp, const void *b, UINT btw, UINT *bw) { (void)fp; (void)b; (void)btw; if (bw) *bw = 0; return FR_OK; }
FRESULT f_close(FIL *fp) { (void)fp; return FR_OK; }
FRESULT f_lseek(FIL *fp, FSIZE_t ofs) { (void)fp; (void)ofs; return FR_OK; }
FRESULT f_opendir(DIR *dp, const TCHAR *p) { (void)dp; (void)p; return FR_NO_PATH; }
FRESULT f_closedir(DIR *dp) { (void)dp; return FR_OK; }
FRESULT f_readdir(DIR *dp, FILINFO *fno) { (void)dp; (void)fno; return FR_NO_FILE; }
FRESULT f_findnext(DIR *dp, FILINFO *fno) { (void)dp; (void)fno; return FR_NO_FILE; }
FRESULT f_unlink(const TCHAR *p) { (void)p; return FR_OK; }

void host_wfi_hook(void) {
  if (wait_count) {
    if (g_inject_cal_sample) {
      const float *src = (g_current_chan == 0) ? g_mock_s11 : g_mock_s21;
      acc_ref_s = 0.0f;
      acc_ref_c = 1e6f;
      acc_samp_c = src[0] * 1e6f;
      acc_samp_s = src[1] * 1e6f;
    }
    wait_count = 0;
  }
}

static void reset_host_state(void) {
  load_default_properties();
  shell_stream = (BaseSequentialStream *)&g_host_shell_stream;
  g_shell_out_len = 0;
  g_shell_out[0] = '\0';
  config._vna_mode = 0;
  config._bandwidth = 0;
  config._harmonic_freq_threshold = FREQUENCY_THRESHOLD;
  cal_status = 0;
  lastsaveid = NO_SAVE_SLOT;
  sweep_points = 21u;
  cal_sweep_points = 21u;
  frequency0 = 1000000u;
  frequency1 = 100000000u;
  cal_frequency0 = 1000000u;
  cal_frequency1 = 100000000u;
  update_frequencies();
  g_inject_cal_sample = false;
  g_mock_s11[0] = g_mock_s11[1] = 0.0f;
  g_mock_s21[0] = g_mock_s21[1] = 0.0f;
  reset_dsp_accumerator();
}

static void run_cmd_cal(const char *arg) {
  char buf[16];
  char *argv[1] = { buf };
  snprintf(buf, sizeof(buf), "%s", arg);
  cmd_cal(1, argv);
}

static void test_syn20_cal_validity_and_singular_eterms(void) {
  reset_host_state();
  g_inject_cal_sample = true;

  // 1) cal reset -> cal on leaves CALSTAT_APPLY off (shell & UI)
  run_cmd_cal("reset");
  CHECK(cal_status == 0);
  run_cmd_cal("on");
  CHECK((cal_status & CALSTAT_APPLY) == 0);
  menu_cal_apply_acb(0, NULL);
  CHECK((cal_status & CALSTAT_APPLY) == 0);

  // 2) cal reset -> cal done with 0 collected standards leaves CALSTAT_APPLY off
  run_cmd_cal("done");
  CHECK((cal_status & CALSTAT_APPLY) == 0);

  // 3) cal open (no cal done) -> cal on leaves CALSTAT_APPLY off (shell & UI)
  g_mock_s11[0] = 0.9f; g_mock_s11[1] = 0.1f;
  run_cmd_cal("open");
  CHECK((cal_status & CALSTAT_OPEN) != 0);
  run_cmd_cal("on");
  CHECK((cal_status & CALSTAT_APPLY) == 0);
  menu_cal_apply_acb(0, NULL);
  CHECK((cal_status & CALSTAT_APPLY) == 0);

  // 4) Finished 1-port cal (ED|ES|ER set, ET clear) turns APPLY on, and toggles off/on
  g_mock_s11[0] = 0.0f; g_mock_s11[1] = 0.0f;
  run_cmd_cal("load");
  g_mock_s11[0] = -0.9f; g_mock_s11[1] = -0.1f;
  run_cmd_cal("short");
  run_cmd_cal("done");
  CHECK((cal_status & (CALSTAT_ED | CALSTAT_ES | CALSTAT_ER | CALSTAT_APPLY)) ==
        (CALSTAT_ED | CALSTAT_ES | CALSTAT_ER | CALSTAT_APPLY));
  CHECK((cal_status & (CALSTAT_ET | CALSTAT_RAW_MASK)) == 0);

  run_cmd_cal("off");
  CHECK((cal_status & CALSTAT_APPLY) == 0);
  run_cmd_cal("on");
  CHECK((cal_status & CALSTAT_APPLY) != 0);
  menu_cal_apply_acb(0, NULL);
  CHECK((cal_status & CALSTAT_APPLY) == 0);
  menu_cal_apply_acb(0, NULL);
  CHECK((cal_status & CALSTAT_APPLY) != 0);

  // 5) Partial recalibration setting raw bit (THRU) must clear & block APPLY until done
  g_mock_s21[0] = 1.0f; g_mock_s21[1] = 0.0f;
  run_cmd_cal("thru");
  CHECK((cal_status & CALSTAT_APPLY) == 0);
  CHECK((cal_status & CALSTAT_THRU) != 0);
  run_cmd_cal("on");
  CHECK((cal_status & CALSTAT_APPLY) == 0);
  run_cmd_cal("done");
  CHECK((cal_status & (CALSTAT_ET | CALSTAT_APPLY)) == (CALSTAT_ET | CALSTAT_APPLY));
}

static void assert_cal_matches_done(uint16_t term_flag, bool use_ui, bool dirty_open_first) {
  float ref_s11[21][2], ref_s21[21][2];
  // 1) Reference path via cal_done()
  reset_host_state();
  g_inject_cal_sample = true;
  if (term_flag == CALSTAT_LOAD) {
    g_mock_s11[0] = 0.02f; g_mock_s11[1] = -0.01f;
    run_cmd_cal("load");
  } else {
    g_mock_s21[0] = 0.005f; g_mock_s21[1] = 0.002f;
    run_cmd_cal("isoln");
  }
  run_cmd_cal("done");
  g_mock_s11[0] = 0.4f; g_mock_s11[1] = -0.2f;
  g_mock_s21[0] = 0.7f; g_mock_s21[1] =  0.1f;
  sweep(false, SWEEP_CH0_MEASURE | SWEEP_CH1_MEASURE | SWEEP_APPLY_CALIBRATION);
  for (int i = 0; i < sweep_points; i++) {
    ref_s11[i][0] = measured[0][i][0]; ref_s11[i][1] = measured[0][i][1];
    ref_s21[i][0] = measured[1][i][0]; ref_s21[i][1] = measured[1][i][1];
  }

  // 2) Direct APPLY without cal_done (cmd_cal "on" or UI menu_cal_apply_acb)
  reset_host_state();
  g_inject_cal_sample = true;
  memset(cal_data, 0, sizeof(cal_data)); // poison ES/ER/ET with zeros
  if (dirty_open_first) {
    g_mock_s11[0] = 0.9f; g_mock_s11[1] = 0.1f;
    run_cmd_cal("open"); // leaves stale raw OPEN in ETERM_ES
    run_cmd_cal("reset");
  }
  if (term_flag == CALSTAT_LOAD) {
    g_mock_s11[0] = 0.02f; g_mock_s11[1] = -0.01f;
    run_cmd_cal("load");
  } else {
    g_mock_s21[0] = 0.005f; g_mock_s21[1] = 0.002f;
    run_cmd_cal("isoln");
  }
  if (use_ui)
    menu_cal_apply_acb(0, NULL);
  else
    run_cmd_cal("on");
  CHECK((cal_status & CALSTAT_APPLY) != 0);

  for (int i = 0; i < sweep_points; i++) {
    CHECK(cal_data[ETERM_ES][i][0] == 0.0f && cal_data[ETERM_ES][i][1] == 0.0f);
    CHECK(cal_data[ETERM_ER][i][0] == 1.0f && cal_data[ETERM_ER][i][1] == 0.0f);
    CHECK(cal_data[ETERM_ET][i][0] == 1.0f && cal_data[ETERM_ET][i][1] == 0.0f);
    if (term_flag == CALSTAT_LOAD)
      CHECK(cal_data[ETERM_EX][i][0] == 0.0f && cal_data[ETERM_EX][i][1] == 0.0f);
    else
      CHECK(cal_data[ETERM_ED][i][0] == 0.0f && cal_data[ETERM_ED][i][1] == 0.0f);
  }

  g_mock_s11[0] = 0.4f; g_mock_s11[1] = -0.2f;
  g_mock_s21[0] = 0.7f; g_mock_s21[1] =  0.1f;
  sweep(false, SWEEP_CH0_MEASURE | SWEEP_CH1_MEASURE | SWEEP_APPLY_CALIBRATION);
  for (int i = 0; i < sweep_points; i++) {
    CHECK(isfinite(measured[0][i][0]) && isfinite(measured[0][i][1]));
    CHECK(isfinite(measured[1][i][0]) && isfinite(measured[1][i][1]));
    CHECK(fabsf(measured[0][i][0] - ref_s11[i][0]) < 1e-6f);
    CHECK(fabsf(measured[0][i][1] - ref_s11[i][1]) < 1e-6f);
    CHECK(fabsf(measured[1][i][0] - ref_s21[i][0]) < 1e-6f && fabsf(measured[1][i][0]) > 0.1f);
    CHECK(fabsf(measured[1][i][1] - ref_s21[i][1]) < 1e-6f);
  }
}

static void test_syn20_load_isoln_apply_and_recall(void) {
  // Case A: RESET -> LOAD -> APPLY (cmd_cal "on" and UI toggle)
  assert_cal_matches_done(CALSTAT_LOAD, false, false);
  assert_cal_matches_done(CALSTAT_LOAD, true,  false);
  // Case B: RESET -> OPEN (stale raw OPEN in ETERM_ES) -> RESET -> LOAD -> APPLY
  assert_cal_matches_done(CALSTAT_LOAD, false, true);
  assert_cal_matches_done(CALSTAT_LOAD, true,  true);
  // Case C: RESET -> ISOLN -> APPLY (cmd_cal "on" and UI toggle)
  assert_cal_matches_done(CALSTAT_ISOLN, false, false);
  assert_cal_matches_done(CALSTAT_ISOLN, true,  false);

  // Case D: caldata_recall() clears CALSTAT_APPLY on invalid raw OPEN|APPLY legacy slot
  reset_host_state();
  memset(&g_host_flash_config, 0xFF, sizeof(g_host_flash_config));
  memset(g_host_flash_props, 0xFF, sizeof(g_host_flash_props));
  current_props._cal_status = CALSTAT_OPEN | CALSTAT_APPLY;
  CHECK(caldata_save(0) == 0);
  checksum_ok = 0;
  current_props._cal_status = 0;
  CHECK(caldata_recall(0) == 0);
  CHECK((cal_status & CALSTAT_APPLY) == 0);
  CHECK((cal_status & CALSTAT_OPEN) != 0);

  // Valid finished slot retains CALSTAT_APPLY on recall
  current_props._cal_status = CALSTAT_ED | CALSTAT_ES | CALSTAT_ER | CALSTAT_APPLY;
  CHECK(caldata_save(1) == 0);
  checksum_ok = 0;
  current_props._cal_status = 0;
  CHECK(caldata_recall(1) == 0);
  CHECK((cal_status & (CALSTAT_ED | CALSTAT_ES | CALSTAT_ER | CALSTAT_APPLY)) ==
        (CALSTAT_ED | CALSTAT_ES | CALSTAT_ER | CALSTAT_APPLY));
}

static void test_syn20_singular_eterms(void) {
  reset_host_state();
  cal_sweep_points = 21u;
  // Identical OPEN and SHORT -> d == 0 -> ideal Es = (0, 0)
  for (int i = 0; i < cal_sweep_points; i++) {
    cal_data[ETERM_ED][i][0] = 0.0f; cal_data[ETERM_ED][i][1] = 0.0f;
    cal_data[CAL_OPEN][i][0] = 0.5f; cal_data[CAL_OPEN][i][1] = -0.25f;
    cal_data[CAL_SHORT][i][0] = 0.5f; cal_data[CAL_SHORT][i][1] = -0.25f;
  }
  cal_status = CALSTAT_OPEN | CALSTAT_SHORT | CALSTAT_LOAD;
  eterm_calc_es();
  for (int i = 0; i < cal_sweep_points; i++) {
    CHECK(isfinite(cal_data[ETERM_ES][i][0]) && cal_data[ETERM_ES][i][0] == 0.0f);
    CHECK(isfinite(cal_data[ETERM_ES][i][1]) && cal_data[ETERM_ES][i][1] == 0.0f);
  }

  // Zero THRU - ISOLN -> sq == 0 -> ideal Et = (1, 0)
  for (int i = 0; i < cal_sweep_points; i++) {
    cal_data[CAL_THRU][i][0] = 0.125f;  cal_data[CAL_THRU][i][1] = -0.125f;
    cal_data[CAL_ISOLN][i][0] = 0.125f; cal_data[CAL_ISOLN][i][1] = -0.125f;
  }
  cal_status |= CALSTAT_THRU | CALSTAT_ISOLN;
  eterm_calc_et();
  for (int i = 0; i < cal_sweep_points; i++) {
    CHECK(isfinite(cal_data[ETERM_ET][i][0]) && cal_data[ETERM_ET][i][0] == 1.0f);
    CHECK(isfinite(cal_data[ETERM_ET][i][1]) && cal_data[ETERM_ET][i][1] == 0.0f);
  }
}

static void shipped_scaled_gamma(float rs, float rc, float ss, float sc, float *g) {
  float inv = 1.0f / rc;
  float rs_rc = rs * inv, sc_rc = sc * inv, ss_rc = ss * inv;
  float rr = rs_rc * rs_rc + 1.0f;
  g[0] = (sc_rc + ss_rc * rs_rc) / rr;
  g[1] = (ss_rc - sc_rc * rs_rc) / rr;
}

static void test_syn21_calculate_gamma(void) {
  reset_host_state();
  float g[2];

  // 1) Quadrature reference (rs = 1e7, rc = 0) gives exact (0.5, 0.25)
  acc_ref_s = 1e7f; acc_ref_c = 0.0f;
  acc_samp_s = 5e6f; acc_samp_c = -2.5e6f;
  calculate_gamma(g);
  CHECK(fabsf(g[0] - 0.5f) < 1e-6f && fabsf(g[1] - 0.25f) < 1e-6f);

  // 2) Zero reference and overflow/NaN reference return finite (0, 0)
  acc_ref_s = 0.0f; acc_ref_c = 0.0f;
  acc_samp_s = 1e5f; acc_samp_c = -1e5f;
  calculate_gamma(g);
  CHECK(g[0] == 0.0f && g[1] == 0.0f);

  acc_ref_s = 1e20f; acc_ref_c = 1e20f;
  calculate_gamma(g);
  CHECK(g[0] == 0.0f && g[1] == 0.0f);

  // 3) repro.c Test 6 distribution (500,000 random cases across 1e3..1e12)
  double worst_dir = 0.0, worst_diff = 0.0;
  uint32_t s = 12345u;
  for (int n = 0; n < 500000; n++) {
    s = s * 1664525u + 1013904223u; double ph  = (s >> 8) * (6.283185307179586 / 16777216.0);
    s = s * 1664525u + 1013904223u; double amp = pow(10.0, 3.0 + 9.0 * ((s >> 8) / 16777216.0));
    s = s * 1664525u + 1013904223u; double gm  = pow(10.0, -5.0 + 5.3 * ((s >> 8) / 16777216.0));
    s = s * 1664525u + 1013904223u; double gp  = (s >> 8) * (6.283185307179586 / 16777216.0);
    double rc = floor(amp * cos(ph)), rs = floor(amp * sin(ph));
    if (rc == 0.0) continue;
    double gr = gm * cos(gp), gi = gm * sin(gp);
    double sc = floor(gr * rc - gi * rs), ss = floor(gr * rs + gi * rc);
    double rr = rs * rs + rc * rc;
    double er = (sc * rc + ss * rs) / rr, ei = (ss * rc - sc * rs) / rr;
    double em = hypot(er, ei);
    if (em == 0.0) continue;
    acc_ref_s = (float)rs; acc_ref_c = (float)rc;
    acc_samp_s = (float)ss; acc_samp_c = (float)sc;
    calculate_gamma(g);
    float shipped[2];
    shipped_scaled_gamma((float)rs, (float)rc, (float)ss, (float)sc, shipped);
    double ed = hypot(g[0] - er, g[1] - ei) / em;
    double df = hypot(g[0] - shipped[0], g[1] - shipped[1]) / em;
    if (ed > worst_dir) worst_dir = ed;
    if (df > worst_diff) worst_diff = df;
  }
  CHECK(worst_dir < 1e-6);
  CHECK(worst_diff < 1e-6);
}

static float bits_to_float(uint32_t u) {
  union { uint32_t u; float f; } x = { u };
  return x.f;
}

static void test_syn30_plot_and_chprintf_nan(void) {
  reset_host_state();
  const float open_v[2]  = { 1.0f, 0.0f };
  const float short_v[2] = { -1.0f, 0.0f };
  const float zero_v[2]  = { 0.0f, 0.0f };
  const float imag1_v[2] = { 0.0f, 1.0f };
  const float q21_v[2]   = { 0.5f, 0.5f };

  // Zero-denominator plot helpers never produce NaN
  CHECK(vna_isinff(resistance(0, open_v)) && reactance(0, open_v) == 0.0f);
  CHECK(vna_isinff(mod_z(0, open_v)));
  CHECK(qualityfactor(0, open_v) == 0.0f);
  CHECK(vna_isinff(parallel_r(0, open_v)) && vna_isinff(parallel_x(0, open_v)));
  CHECK(mod_y(0, open_v) == 0.0f);

  CHECK(vna_isinff(conductance(0, short_v)) && susceptance(0, short_v) == 0.0f);
  CHECK(qualityfactor(0, short_v) == 0.0f);
  CHECK(vna_isinff(mod_y(0, short_v)));
  CHECK(parallel_r(0, short_v) == 0.0f && vna_isinff(parallel_x(0, short_v)));

  CHECK(vna_isinff(series_c(0, zero_v)));
  CHECK(vna_isinff(parallel_x(0, zero_v)));
  CHECK(vna_isinff(qualityfactor(0, imag1_v)) && vna_isinff(parallel_r(0, imag1_v)));

  CHECK(vna_isinff(s21shunt_r(0, open_v)) && s21shunt_x(0, open_v) == 0.0f);
  CHECK(vna_isinff(s21shunt_z(0, open_v)));
  CHECK(vna_isinff(s21series_r(0, zero_v)) && s21series_x(0, zero_v) == 0.0f);
  CHECK(vna_isinff(s21series_z(0, zero_v)));
  CHECK(s21_qualityfactor(0, zero_v) == 0.0f && s21_qualityfactor(0, open_v) == 0.0f);
  CHECK(vna_isinff(s21_qualityfactor(0, q21_v)));

  // Zero-frequency guard for L/C helpers
  frequency0 = 0u;
  frequency1 = 1000000u;
  update_frequencies();
  CHECK(vna_isinff(series_c(0, imag1_v)) && series_l(0, imag1_v) == 0.0f);
  CHECK(parallel_c(0, imag1_v) == 0.0f && parallel_l(0, imag1_v) == 0.0f);

  // Bit-level vna_isnanf & chprintf NaN handling (must survive -ffast-math)
  float qnan  = bits_to_float(0x7FC00000u);
  float snan  = bits_to_float(0x7F800001u);
  float nnan  = bits_to_float(0xFFC00000u);
  float pinf  = bits_to_float(0x7F800000u);
  float ninf  = bits_to_float(0xFF800000u);
  CHECK(vna_isnanf(qnan) && vna_isnanf(snan) && vna_isnanf(nnan));
  CHECK(!vna_isnanf(pinf) && !vna_isnanf(ninf) && !vna_isnanf(0.0f));

  char buf[32];
  plot_printf(buf, sizeof(buf), "%.2f", (double)qnan);
  CHECK(strcmp(buf, "NaN") == 0);
  plot_printf(buf, sizeof(buf), "%.3F", (double)nnan);
  CHECK(strcmp(buf, "NaN") == 0);
  plot_printf(buf, sizeof(buf), "%+06.2f", (double)snan);
  CHECK(strcmp(buf, "   NaN") == 0);
  plot_printf(buf, sizeof(buf), "%j.2f", (double)qnan);
  CHECK(strcmp(buf, "NaN") == 0);
  plot_printf(buf, sizeof(buf), "%b.2f", 0x7FC00001u);
  CHECK(strcmp(buf, "NaN") == 0);
  plot_printf(buf, sizeof(buf), "%.2f", (double)pinf);
  CHECK(strcmp(buf, "\x19 ") == 0);
  plot_printf(buf, sizeof(buf), "%.2f", (double)ninf);
  CHECK(strcmp(buf, "-\x19 ") == 0);
  plot_printf(buf, sizeof(buf), "%.2f", 1.25);
  CHECK(strcmp(buf, "1.25") == 0);
}

int main(void) {
  test_syn20_cal_validity_and_singular_eterms();
  test_syn20_load_isoln_apply_and_recall();
  test_syn20_singular_eterms();
  test_syn21_calculate_gamma();
  test_syn30_plot_and_chprintf_nan();
  printf("test_wi6_cal_gamma: all checks passed\n");
  return 0;
}
