#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Include real firmware translation units with minimal host stubs.
#define main firmware_main
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wsign-compare"
#pragma GCC diagnostic ignored "-Wundef"
#include "../../common.c"
#include "../../nanovna.h"
static config_t g_wi2_flash_config;
static uint8_t  g_wi2_flash_area[SAVEAREA_MAX * SAVE_PROP_CONFIG_SIZE];
#undef SAVE_CONFIG_ADDR
#undef SAVE_PROP_CONFIG_ADDR
#define SAVE_CONFIG_ADDR      ((uintptr_t)&g_wi2_flash_config)
#define SAVE_PROP_CONFIG_ADDR ((uintptr_t)g_wi2_flash_area)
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
#pragma GCC diagnostic pop
#undef main

#define CHECK(cond) \
  do { \
    if (!(cond)) { \
      fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
      exit(1); \
    } \
  } while (0)

// -------- Host stubs for hardware/UI/DSP dependencies --------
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
uint8_t operation_requested = 0;

// Test observability hooks
static uint16_t g_last_sweep_ch_mask = 0;
static int g_sweep_calls = 0;
static uint32_t g_sample_call_count = 0;
static int g_ch0_samples = 0;
static int g_ch1_samples = 0;
static bool g_inject_s11_in_sample = false;
static float g_mock_s11[2] = {0.5f, -0.25f};
static float g_mock_s21[2] = {0.2f, 0.1f};
static uint8_t g_current_chan = 0;

static properties_t g_saved_flash_props[SAVEAREA_MAX];
static bool g_saved_flash_valid[SAVEAREA_MAX];
static int g_flash_save_calls = 0;

static char g_shell_out[8192];
static size_t g_shell_out_len = 0;

static void reset_shell_out(void) {
  g_shell_out_len = 0;
  g_shell_out[0] = '\0';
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

int chsnprintf(char *str, size_t size, const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(str, size, fmt, ap);
  va_end(ap);
  return n;
}

void vna_math_init(void) {}
void adc_init(void) {}
int16_t adc_vbat_read(void) { return 4000; }
void i2c_start(void) {}
void i2c_set_timings(uint32_t t) { (void)t; }
void initI2S(void *b, uint16_t c) { (void)b; (void)c; }
void initTimers(void) {}
void initPal(void) {}
void extStart(void) {}
void ext_channel_enable(uint16_t c, uint16_t m) { (void)c; (void)m; }
void rtc_init(void) {}
void rtc_set_time(uint32_t dr, uint32_t tr) { (void)dr; (void)tr; }
uint32_t rtc_get_tr_bin(void) { return 0; }
uint32_t rtc_get_dr_bin(void) { return 0; }
void rtc_set_cal(float ppm) { (void)ppm; }
float rtc_get_cal(void) { return 0.0f; }
void palSetPadMode(GPIO_TypeDef *p, int b, uint32_t m) { (void)p; (void)b; (void)m; }
void palSetPadGroupMode(GPIO_TypeDef *p, uint32_t mask, uint32_t m) { (void)p; (void)mask; (void)m; }
void lcd_init(void) {}
void lcd_set_flip(bool f) { (void)f; }
void lcd_set_background(uint16_t c) { (void)c; }
void lcd_fill(int x, int y, int w, int h) { (void)x; (void)y; (void)w; (void)h; }
void lcd_setBrightness(uint16_t b) { (void)b; }
void ui_init(void) {}
void ui_process(void) {}
void ui_enter_dfu(void) {}
void ui_touch_draw_test(void) {}
void touch_start_watchdog(void) {}
void touch_wait_release(void) {}
void plot_init(void) {}
void draw_all(void) {}
void update_grid(freq_t start, freq_t stop) { (void)start; (void)stop; }
void request_to_redraw(uint16_t mask) { redraw_request |= mask; }
void request_battery_redraw(void) {}
void plot_set_measure_mode(uint8_t m) { (void)m; }
void si5351_init(void) {}
void si5351_disable_output(void) {}
void si5351_enable_output(void) {}
void si5351_set_frequency_offset(int32_t o) { (void)o; }
int si5351_set_frequency(uint32_t f, uint8_t d) { (void)f; (void)d; return 0; }
void si5351_set_power(uint8_t d) { (void)d; }
void si5351_set_band_mode(uint16_t t) { (void)t; }
void si5351_bulk_write(const uint8_t *b, int l) { (void)b; (void)l; }
bool si5351_bulk_read(uint8_t r, uint8_t *b, int l) { (void)r; (void)b; (void)l; return false; }
void si5351_set_timing(int i, int v) { (void)i; (void)v; }
void si5351_update_band_config(int idx, uint32_t p, uint32_t v) { (void)idx; (void)p; (void)v; }
void si5351_set_tcxo(uint32_t x) { (void)x; }
uint32_t si5351_get_frequency(void) { return 0; }
void tlv320aic3204_init(void) {}
void tlv320aic3204_select(uint8_t ch) { g_current_chan = ch; }
void tlv320aic3204_set_gain(uint8_t lg, uint8_t rg) { (void)lg; (void)rg; }
void tlv320aic3204_write_reg(uint8_t p, uint8_t r, uint8_t v) { (void)p; (void)r; (void)v; }
void dsp_process(audio_sample_t *s, size_t l) { (void)s; (void)l; }
void reset_dsp_accumerator(void) {}
void calculate_gamma(float *gamma) {
  g_sample_call_count++;
  if (g_current_chan == 0) {
    g_ch0_samples++;
    gamma[0] = g_inject_s11_in_sample ? g_mock_s11[0] : 0.0f;
    gamma[1] = g_inject_s11_in_sample ? g_mock_s11[1] : 0.0f;
  } else {
    g_ch1_samples++;
    gamma[0] = g_mock_s21[0];
    gamma[1] = g_mock_s21[1];
  }
}
void fetch_amplitude(float *gamma) { calculate_gamma(gamma); }
void fetch_amplitude_ref(float *gamma) { calculate_gamma(gamma); }
void set_bandwidth_config(uint16_t bw) { (void)bw; }

// Exact ZEETK band table from si5351.c:473-510
uint32_t si5351_get_harmonic_lvl(uint32_t freq) {
  static const uint32_t band_freq[10] = {0u, 32000u, 130000000u, 1u, 588000000u, 3u, 5u, 7u, 9u, 11u};
  for (uint32_t i = 0; i < 10; i++) {
    uint32_t f = band_freq[i];
    if (f < 20u)
      f *= config._harmonic_freq_threshold;
    if (freq <= f)
      return i;
  }
  return 9u;
}

int flash_erase_pages(uint32_t addr, uint32_t sz) { (void)addr; (void)sz; return 0; }
int flash_program_half_word_buffer(uint16_t *dst, uint16_t *data, uint16_t size) {
  memcpy(dst, data, size);
  uintptr_t addr = (uintptr_t)dst;
  if (addr >= SAVE_PROP_CONFIG_ADDR && addr < SAVE_PROP_CONFIG_ADDR + SAVEAREA_MAX * SAVE_PROP_CONFIG_SIZE) {
    int slot = (int)((addr - SAVE_PROP_CONFIG_ADDR) / SAVE_PROP_CONFIG_SIZE);
    if (slot >= 0 && slot < SAVEAREA_MAX && size <= sizeof(properties_t)) {
      memcpy(&g_saved_flash_props[slot], data, size);
      g_saved_flash_valid[slot] = true;
      g_flash_save_calls++;
    }
  }
  return 0;
}

void vna_fft(float *data, int len, int dir) { (void)data; (void)len; (void)dir; }
void vna_sincosf(float angle, float *s, float *c) {
  float rad = angle * 6.283185307179586f;
  *s = sinf(rad);
  *c = cosf(rad);
}
float vna_expf(float x) { return expf(x); }
float vna_logf(float x) { return logf(x); }
float vna_atan2f(float y, float x) { return atan2f(y, x); }
float vna_modff(float x, float *iptr) { return modff(x, iptr); }
float vna_cbrtf(float x) { return cbrtf(x); }
void fft(float array[][2], const uint8_t dir) { (void)array; (void)dir; }
uint16_t plot_get_measure_channels(void) { return 0; }
void shell_restore_console(void) {}
void host_wfi_hook(void) {
  if (wait_count)
    wait_count = 0;
}

extern inline freq_t get_sweep_frequency(uint16_t type);
extern inline uint32_t get_backup_data32(uint16_t id);
extern inline void set_backup_data32(uint16_t id, uint32_t data);

const trace_info_t trace_info_list[MAX_TRACE_TYPE] = {{0}};
void lcd_clear_screen(void) {}
void lcd_read_memory(int x, int y, int w, int h, uint16_t *out) { (void)x; (void)y; (void)w; (void)h; (void)out; }
void request_to_draw_marker(uint16_t idx) { (void)idx; }
const char *get_trace_typename(int t, int f) { (void)t; (void)f; return "LOGMAG"; }
void apply_VNA_mode(uint16_t idx, vna_mode_ops op) { (void)idx; (void)op; }
void ui_touch_cal_exec(void) {}
void ui_message_box(const char *h, const char *t, uint32_t d) { (void)h; (void)t; (void)d; }
void remote_touch_set(uint16_t s, int16_t x, int16_t y) { (void)s; (void)x; (void)y; }
DSTATUS disk_initialize(BYTE pdrv) { (void)pdrv; return 0; }
FRESULT f_mount(FATFS *fs, const TCHAR *path, BYTE opt) { (void)fs; (void)path; (void)opt; return FR_OK; }
FRESULT f_open(FIL *fp, const TCHAR *path, BYTE mode) { (void)fp; (void)path; (void)mode; return FR_NO_FILE; }
FRESULT f_read(FIL *fp, void *buff, UINT btr, UINT *br) { (void)fp; (void)buff; (void)btr; if (br) *br = 0; return FR_OK; }
FRESULT f_close(FIL *fp) { (void)fp; return FR_OK; }
FRESULT f_opendir(DIR *dp, const TCHAR *path) { (void)dp; (void)path; return FR_NO_PATH; }
FRESULT f_closedir(DIR *dp) { (void)dp; return FR_OK; }
FRESULT f_findnext(DIR *dp, FILINFO *fno) { (void)dp; (void)fno; return FR_NO_FILE; }
FRESULT f_unlink(const TCHAR *path) { (void)path; return FR_OK; }

// Helpers to drive real firmware state
static void init_host_firmware_state(void) {
  load_default_properties();
  shell_stream = (BaseSequentialStream *)&SDU1;
  config._harmonic_freq_threshold = 300000110u;
  config._bandwidth = 0; // avoid LCD progress draw in sweep()
  sweep_mode = SWEEP_ENABLE;
  pre_scan_sweep_points = POINTS_COUNT_DEFAULT;
  wait_count = 0;
  p_sweep = 0;
  g_last_sweep_ch_mask = 0;
  g_sweep_calls = 0;
  g_sample_call_count = 0;
  g_ch0_samples = 0;
  g_ch1_samples = 0;
  g_inject_s11_in_sample = false;
  memset(g_saved_flash_valid, 0, sizeof(g_saved_flash_valid));
  g_flash_save_calls = 0;
  update_frequencies();
  reset_shell_out();
}

static void run_cmd_scan(int argc, char *argv[]) {
  reset_shell_out();
  cmd_scan(argc, argv);
}

static void test_syn03_scan_interpolation(void) {
  init_host_firmware_state();
  cal_frequency0 = 50000u;
  cal_frequency1 = 900000000u;
  cal_sweep_points = 101u;
  sweep_points = 101u;
  cal_status = CALSTAT_APPLY | CALSTAT_ES | CALSTAT_ER | CALSTAT_ED;
  for (int i = 0; i < 101; i++) {
    cal_data[ETERM_ED][i][0] = (float)i;
    cal_data[ETERM_ED][i][1] = 0.0f;
    cal_data[ETERM_ER][i][0] = 1.0f;
    cal_data[ETERM_ER][i][1] = 0.0f;
    cal_data[ETERM_ES][i][0] = 0.0f;
    cal_data[ETERM_ES][i][1] = 0.0f;
  }

  // 51-pt scan on exact cal range must interpolate (point 1 is 18.04 MHz -> row 2, not row 1).
  char *scan51[] = {"50000", "900000000", "51", "2"};
  run_cmd_scan(4, scan51);
  CHECK(sweep_points == 51u);
  CHECK(pre_scan_sweep_points == 101u);
  CHECK(fabsf(measured[0][1][0] - (-2.0f)) < 1e-4f);
  CHECK(fabsf(measured[0][50][0] - (-100.0f)) < 1e-4f);

  // 2-arg scan right after 51-pt scan still uses 51 pts and interpolates.
  char *scan_same_pts[] = {"50000", "900000000"};
  run_cmd_scan(2, scan_same_pts);
  CHECK(fabsf(measured[0][1][0] - (-2.0f)) < 1e-4f);

  // 101-pt scan on exact cal range matches calibration grid cleanly.
  char *scan101[] = {"50000", "900000000", "101", "2"};
  run_cmd_scan(4, scan101);
  CHECK(fabsf(measured[0][1][0] - (-1.0f)) < 1e-4f);
  CHECK(fabsf(measured[0][100][0] - (-100.0f)) < 1e-4f);

  puts("PASS: SYN-03 cmd_scan checks needInterpolate against requested points");
}

static void test_syn04_cal_interpolate_oob(void) {
  init_host_firmware_state();
  cal_sweep_points = 101u;
  cal_frequency0 = 1000000u;
  cal_frequency1 = 301000000u;

  for (int i = 0; i < 101; i++) {
    cal_data[ETERM_ED][i][0] = 1000.0f + (float)i;
    cal_data[ETERM_ED][i][1] = 0.0f;
    // Canary in the adjacent ETERM_ES[0] slot (what row 101 of ETERM_ED aliases).
    cal_data[ETERM_ES][i][0] = (i == 0) ? 999999.0f : 1.0f;
    cal_data[ETERM_ES][i][1] = 0.0f;
  }

  float c_data[CAL_TYPE_COUNT][2];
  for (freq_t f = 298000000u; f < 301000000u; f += 10000u) {
    cal_interpolate(-1, f, c_data);
    CHECK(c_data[ETERM_ED][0] < 2000.0f);
  }
  cal_interpolate(-1, 300500000u, c_data);
  CHECK(fabsf(c_data[ETERM_ED][0] - 1100.0f) < 1e-6f);

  // Full cal-stop scan 100 MHz..1995 MHz in 5 MHz steps (start 50 kHz, 101 pts).
  cal_frequency0 = 50000u;
  for (freq_t stop = 100000000u; stop <= 1995000000u; stop += 5000000u) {
    cal_frequency1 = stop;
    freq_t step = (stop - 50000u) / 100u;
    for (freq_t f = stop - step + 1000u; f < stop; f += step / 50u + 1u) {
      cal_interpolate(-1, f, c_data);
      CHECK(c_data[ETERM_ED][0] < 2000.0f);
    }
  }
  puts("PASS: SYN-04 cal_interpolate next-band crossing has 0 out-of-range reads");
}

static void test_syn05_enhanced_response_scan(void) {
  init_host_firmware_state();
  cal_frequency0 = 50000u;
  cal_frequency1 = 900000000u;
  cal_sweep_points = 101u;
  sweep_points = 101u;
  cal_status = CALSTAT_APPLY | CALSTAT_ENHANCED_RESPONSE |
               CALSTAT_ES | CALSTAT_ER | CALSTAT_ET | CALSTAT_ED | CALSTAT_EX;

  for (int i = 0; i < 101; i++) {
    cal_data[ETERM_ED][i][0] = 0.0f; cal_data[ETERM_ED][i][1] = 0.0f;
    cal_data[ETERM_EX][i][0] = 0.0f; cal_data[ETERM_EX][i][1] = 0.0f;
    cal_data[ETERM_ER][i][0] = 1.0f; cal_data[ETERM_ER][i][1] = 0.0f;
    cal_data[ETERM_ET][i][0] = 1.0f; cal_data[ETERM_ET][i][1] = 0.0f;
    cal_data[ETERM_ES][i][0] = 0.5f; cal_data[ETERM_ES][i][1] = 0.0f;
  }

  // S11m = 0.4 -> S11a = 0.4 / (1 + 0.5*0.4) = 1/3; S21m = 0.6 -> S21a = 0.6 * (1 - 0.5*(1/3)) = 0.5
  g_inject_s11_in_sample = true;
  g_mock_s11[0] = 0.4f; g_mock_s11[1] = 0.0f;
  g_mock_s21[0] = 0.6f; g_mock_s21[1] = 0.0f;

  // Mask 4 (S21 only output) with enhanced response + calibration enabled:
  // must measure CH0 too, apply exact S11a factor, and output only S21 (2 floats/line).
  char *scan_er_s21[] = {"50000", "900000000", "11", "4"};
  run_cmd_scan(4, scan_er_s21);
  CHECK(g_ch0_samples == 11);
  CHECK(g_ch1_samples == 11);
  for (int i = 0; i < 11; i++)
    CHECK(fabsf(measured[1][i][0] - 0.5f) < 1e-5f);
  int lines = 0;
  for (size_t k = 0; k < g_shell_out_len; k++)
    if (g_shell_out[k] == '\n') lines++;
  CHECK(lines == 11);
  // 2 floats per line -> exactly 2 spaces per line ("0.500000 0.000000 \r\n")
  int spaces = 0;
  for (size_t k = 0; k < g_shell_out_len; k++)
    if (g_shell_out[k] == ' ') spaces++;
  CHECK(spaces == 22);

  // Uncalibrated S21-only scan (mask 4 | 8 = 12) must NOT force CH0.
  g_ch0_samples = 0;
  g_ch1_samples = 0;
  char *scan_uncal[] = {"50000", "900000000", "11", "12"};
  run_cmd_scan(4, scan_uncal);
  CHECK(g_ch0_samples == 0);
  CHECK(g_ch1_samples == 11);

  // Calibrated non-enhanced S21-only scan must NOT force CH0.
  cal_status &= ~CALSTAT_ENHANCED_RESPONSE;
  g_ch0_samples = 0;
  g_ch1_samples = 0;
  run_cmd_scan(4, scan_er_s21);
  CHECK(g_ch0_samples == 0);
  CHECK(g_ch1_samples == 11);

  // Direct sweep() with SWEEP_CH1_MEASURE only and enhanced response must zero-init data[0..1].
  cal_status |= CALSTAT_ENHANCED_RESPONSE;
  sweep_points = 3u;
  set_frequencies(50000u, 900000000u, 3u);
  sweep(false, SWEEP_CH1_MEASURE | SWEEP_APPLY_CALIBRATION);
  for (int i = 0; i < 3; i++)
    CHECK(fabsf(measured[1][i][0] - 0.6f) < 1e-5f);

  puts("PASS: SYN-05 enhanced-response S21 scan measures CH0 without altering output mask");
}

static void test_syn02_scan_cal_grid_restore(void) {
  init_host_firmware_state();
  frequency0 = 50000u;
  frequency1 = 900000000u;
  sweep_points = 101u;
  update_frequencies();

  // 1) scan -> frequencies/data keep scan grid -> multiple scans preserve original 101
  char *s1[] = {"100000000", "200000000", "51", "7"};
  run_cmd_scan(4, s1);
  CHECK(sweep_points == 51u);
  CHECK((sweep_mode & SWEEP_SCAN_GRID) != 0);
  CHECK((sweep_mode & SWEEP_ENABLE) == 0);

  reset_shell_out();
  cmd_frequencies(0, NULL);
  CHECK(strstr(g_shell_out, "100000000") != NULL);
  CHECK(strstr(g_shell_out, "200000000") != NULL);
  reset_shell_out();
  char *d0[] = {"0"};
  cmd_data(1, d0);
  int data_lines = 0;
  for (size_t k = 0; k < g_shell_out_len; k++)
    if (g_shell_out[k] == '\n') data_lines++;
  CHECK(data_lines == 51);
  CHECK(sweep_points == 51u);
  CHECK((sweep_mode & SWEEP_SCAN_GRID) != 0);

  char *s2[] = {"200000000", "300000000", "21", "7"};
  run_cmd_scan(4, s2);
  CHECK(sweep_points == 21u);
  CHECK(pre_scan_sweep_points == 101u);

  // update_backup_data() while scan grid is installed must persist pre-scan 101, not 21
  host_rtc.BKP0R = 0u;
  update_backup_data();
  CHECK((host_rtc.BKP0R & 0x1FFu) == 101u);

  // Exit A: cmd_resume
  cmd_resume(0, NULL);
  CHECK(sweep_points == 101u);
  CHECK((sweep_mode & SWEEP_SCAN_GRID) == 0);
  CHECK((sweep_mode & SWEEP_ENABLE) != 0);
  CHECK(getFrequency(0) == 50000u);
  CHECK(getFrequency(100) == 900000000u);

  // Exit B: toggle_sweep (front-panel resume)
  run_cmd_scan(4, s1);
  CHECK(sweep_points == 51u);
  toggle_sweep();
  CHECK(sweep_points == 101u);
  CHECK((sweep_mode & SWEEP_SCAN_GRID) == 0);
  CHECK((sweep_mode & SWEEP_ENABLE) != 0);
  CHECK(getFrequency(0) == 50000u);

  // Exit C: cal_collect restores grid before recording cal_frequency/cal_sweep_points
  run_cmd_scan(4, s1);
  CHECK(sweep_points == 51u);
  cal_collect(CAL_LOAD);
  CHECK(sweep_points == 101u);
  CHECK((sweep_mode & SWEEP_SCAN_GRID) == 0);
  CHECK(cal_frequency0 == 50000u);
  CHECK(cal_frequency1 == 900000000u);
  CHECK(cal_sweep_points == 101u);
  CHECK(getFrequency(0) == 50000u);
  CHECK(getFrequency(100) == 900000000u);

  // Exit D: set_sweep_frequency (including ST_STEP)
  run_cmd_scan(4, s1);
  set_sweep_frequency(ST_START, 1000000u);
  CHECK(sweep_points == 101u);
  CHECK((sweep_mode & SWEEP_SCAN_GRID) == 0);
  CHECK(frequency0 == 1000000u);
  CHECK(getFrequency(0) == 1000000u);

  run_cmd_scan(4, s1);
  set_sweep_frequency(ST_STEP, 1000000u);
  // Restored sweep_points is 101 -> step * (101 - 1) + frequency0(1000000) = 101000000
  CHECK(sweep_points == 101u);
  CHECK(frequency1 == 101000000u);

  // Exit E: set_sweep_points(51) after a 51-pt scan must still restore range and clear flag
  run_cmd_scan(4, s1);
  set_sweep_points(51u);
  CHECK(sweep_points == 51u);
  CHECK((sweep_mode & SWEEP_SCAN_GRID) == 0);
  CHECK(getFrequency(0) == 1000000u);
  CHECK(getFrequency(50) == 101000000u);
  set_sweep_points(101u);

  // Exit F: caldata_save restores pre-scan sweep_points before writing flash
  run_cmd_scan(4, s1);
  CHECK(caldata_save(0) == 0);
  CHECK(sweep_points == 101u);
  CHECK((sweep_mode & SWEEP_SCAN_GRID) == 0);
  CHECK(g_saved_flash_valid[0]);
  CHECK(g_saved_flash_props[0]._sweep_points == 101u);

  // Exit G: reset_sweep_frequency clears SWEEP_SCAN_GRID
  cal_sweep_points = 101u;
  run_cmd_scan(4, s1);
  reset_sweep_frequency();
  CHECK((sweep_mode & SWEEP_SCAN_GRID) == 0);
  CHECK(sweep_points == 101u);

  // Error-term and cal_done checks when sweep_points changes between cal_collect and cal_done
  init_host_firmware_state();
  frequency0 = 50000u;
  frequency1 = 900000000u;
  sweep_points = 101u;
  update_frequencies();
  g_inject_s11_in_sample = true;
  g_mock_s11[0] = 0.0f; g_mock_s11[1] = 0.0f;
  cal_collect(CAL_LOAD);
  g_mock_s11[0] = 1.0f; g_mock_s11[1] = 0.0f;
  cal_collect(CAL_OPEN);
  g_mock_s11[0] = -1.0f; g_mock_s11[1] = 0.0f;
  cal_collect(CAL_SHORT);
  g_mock_s21[0] = 0.5f; g_mock_s21[1] = 0.0f;
  cal_collect(CAL_THRU);
  g_mock_s21[0] = 0.0f; g_mock_s21[1] = 0.0f;
  cal_collect(CAL_ISOLN);

  // Before cal_done(), row 100 holds raw CAL_SHORT (-1.0) and CAL_THRU (0.5).
  // After set_sweep_points(51), cal_done() must still convert all cal_sweep_points (101) rows.
  CHECK(fabsf(cal_data[CAL_SHORT][100][0] - (-1.0f)) < 1e-5f);
  CHECK(fabsf(cal_data[CAL_THRU][100][0] - 0.5f) < 1e-5f);
  set_sweep_points(51u);
  cal_done();
  CHECK(cal_sweep_points == 101u);
  CHECK((cal_status & CALSTAT_INTERPOLATED) != 0);
  CHECK(fabsf(cal_data[ETERM_ER][100][0] - 1.0f) < 1e-5f);
  CHECK(fabsf(cal_data[ETERM_ET][100][0] - 2.0f) < 1e-5f);

  // When sweep_points matches cal_sweep_points, cal_done clears CALSTAT_INTERPOLATED
  set_sweep_points(101u);
  cal_status |= CALSTAT_INTERPOLATED;
  cal_done();
  CHECK((cal_status & CALSTAT_INTERPOLATED) == 0);

  puts("PASS: SYN-02 non-destructive scan grid, restore sites, eterm loops, and cal_done");
}

static void test_syn19_single_point_freq(void) {
  init_host_firmware_state();
  set_frequencies(145000000u, 145000000u, 1u);
  CHECK(getFrequency(0) == 145000000u);
  CHECK(getFrequencyStep() == 0u);

  set_frequencies(100000000u, 200000000u, 1u);
  CHECK(getFrequency(0) == 100000000u);
  CHECK(getFrequencyStep() == 0u);

  // Also run cmd_scan with 1 point and BANDWIDTH_100 to guard sweep() progress-bar div
  config._bandwidth = BANDWIDTH_100;
  char *scan1[] = {"145000000", "145000000", "1", "7"};
  run_cmd_scan(4, scan1);
  CHECK(sweep_points == 1u);
  CHECK(strstr(g_shell_out, "145000000") != NULL);
  cmd_resume(0, NULL);
  CHECK(sweep_points == POINTS_COUNT_DEFAULT);

  puts("PASS: SYN-19 set_frequencies(1) and 1-pt cmd_scan avoid division by zero");
}

static void test_shell_stimulus_keywords(void) {
  init_host_firmware_state();
  char *range[] = {"100000000", "200000000"};
  char *span[] = {"span", "40000000"};
  char *cw[] = {"cw", "40000000"};
  cmd_sweep(2, range);
  cmd_sweep(2, span);
  CHECK(frequency0 == 130000000u && frequency1 == 170000000u);
  cmd_sweep(2, range);
  cmd_sweep(2, cw);
  CHECK(frequency0 == 40000000u && frequency1 == 40000000u);
}

static void test_time_domain_window(void) {
  // Compare with the same truncation order, evaluated as a double series.
  for (int i = 0; i <= 4096; ++i) {
    float z = 42.25f * i / 4096;
    double sum = 1.0, term = 1.0;
    for (int n = 1; n <= 12; ++n) {
      term *= (double)z / (n * n);
      sum += term;
    }
    CHECK(fabs(bessel_I0_ext(z) - sum) <= 1e-6 * sum);
  }

  // The FFT stub is an identity, so a flat input exposes the normalized window.
  init_host_firmware_state();
  const unsigned windows[] = {TD_WINDOW_MINIMUM, TD_WINDOW_NORMAL, TD_WINDOW_MAXIMUM};
  for (unsigned w = 0; w < ARRAY_COUNT(windows); ++w) {
    props_mode = DOMAIN_TIME | TD_FUNC_BANDPASS | windows[w];
    for (int points = 1; points <= 51; points += 50) {
      sweep_points = points;
      for (int i = 0; i < points; ++i) {
        measured[1][i][0] = 1.0f;
        measured[1][i][1] = -1.0f;
      }
      measured[1][points][0] = 123.0f;
      measured[0][0][0] = 456.0f;
      transform_domain(SWEEP_CH1_MEASURE);
      double sum = 0;
      for (int i = 0; i < points; ++i) {
        CHECK(measured[1][i][0] == -measured[1][i][1]);
        CHECK(measured[1][i][0] == measured[1][points - i - 1][0]);
        sum += measured[1][i][0];
      }
      CHECK(fabs(sum - 1.0) < 1e-6);
      CHECK(measured[1][points][0] == 123.0f && measured[0][0][0] == 456.0f);
    }
  }
  puts("PASS: Kaiser series, normalization and active-grid writeback");
}

static void test_data_command_is_waitable(void) {
  char line[] = "data 0";
  const VNAShellCommand *scp = VNAShell_parceLine(line);
  CHECK(scp != NULL);
  CHECK(strcmp(scp->sc_name, "data") == 0);
  CHECK((scp->flags & CMD_WAIT_MUTEX) != 0);
  puts("PASS: data command waits for a coherent sweep snapshot");
}

int main(void) {
  test_time_domain_window();
  test_shell_stimulus_keywords();
  test_syn03_scan_interpolation();
  test_syn04_cal_interpolate_oob();
  test_syn05_enhanced_response_scan();
  test_syn02_scan_cal_grid_restore();
  test_syn19_single_point_freq();
  test_data_command_is_waitable();
  return 0;
}
