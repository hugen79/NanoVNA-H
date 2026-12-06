#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "tests/host/stubs/hal.h"

#define _base_sequential_stream_methods \
  size_t (*write)(void *, const uint8_t *, size_t); \
  size_t (*read)(void *, uint8_t *, size_t); \
  msg_t (*put)(void *, uint8_t); \
  msg_t (*get)(void *);

// Include real firmware translation units directly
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
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#pragma GCC diagnostic ignored "-Wunused-but-set-variable"
#include "../../plot.c"
#pragma GCC diagnostic pop
#undef main

// Synthetic STM32F0 ADC registers to test NANOVNA_STM32_F072/adc_v1.c directly
typedef struct {
  volatile uint32_t ISR;
  volatile uint32_t IER;
  volatile uint32_t CR;
  volatile uint32_t CFGR1;
  volatile uint32_t CFGR2;
  volatile uint32_t SMPR;
  uint32_t RESERVED1;
  uint32_t RESERVED2;
  volatile uint32_t TR;
  uint32_t RESERVED3;
  volatile uint32_t CHSELR;
  volatile uint32_t DR;
} HostADC_TypeDef;

typedef struct {
  volatile uint32_t CCR;
} HostADCCommon_TypeDef;

static HostADC_TypeDef host_adc1_regs;
static HostADCCommon_TypeDef host_adc_common_regs;
static uint32_t g_cr_on_adstp = 0;
static uint32_t g_cr_on_addis = 0;
static bool g_saw_adstp = false;
static bool g_saw_addis = false;
static bool g_saw_adcal = false;
static int g_adc_poll_guard = 0;

#define ADC_CR_ADEN        (1u << 0)
#define ADC_CR_ADDIS       (1u << 1)
#define ADC_CR_ADSTART     (1u << 2)
#define ADC_CR_ADSTP       (1u << 4)
#define ADC_CR_ADCAL       (1u << 31)
#define ADC_ISR_ADRDY      (1u << 0)
#define ADC_ISR_AWD        (1u << 7)
#define ADC_IER_AWDIE      (1u << 7)
#define ADC_CFGR1_AWDEN    (1u << 23)
#define ADC_CFGR1_EXTEN_0  (1u << 10)
#define ADC_CFGR1_EXTSEL_0 (1u << 6)
#define ADC_CFGR1_EXTSEL_1 (1u << 7)
#define ADC_CFGR1_EXTSEL_2 (1u << 8)
#define ADC_CCR_VREFEN     (1u << 22)
#define ADC_CCR_VBATEN     (1u << 24)
#define ADC_CHSELR_CHSEL17 (1u << 17)
#define ADC_CHSELR_CHSEL18 (1u << 18)

static HostADC_TypeDef *host_vna_adc(void) {
  if (++g_adc_poll_guard > 200) {
    fprintf(stderr, "FAIL: ADC poll guard exceeded (CR=0x%08x ISR=0x%08x)\n",
            host_adc1_regs.CR, host_adc1_regs.ISR);
    exit(1);
  }
  if (host_adc1_regs.CR & ADC_CR_ADSTP) {
    g_saw_adstp = true;
    g_cr_on_adstp = host_adc1_regs.CR;
    host_adc1_regs.CR &= ~(ADC_CR_ADSTART | ADC_CR_ADSTP);
  }
  if (host_adc1_regs.CR & ADC_CR_ADDIS) {
    g_saw_addis = true;
    g_cr_on_addis = host_adc1_regs.CR;
    host_adc1_regs.CR &= ~(ADC_CR_ADEN | ADC_CR_ADDIS);
  }
  if (host_adc1_regs.CR & ADC_CR_ADCAL) {
    g_saw_adcal = true;
    host_adc1_regs.CR &= ~ADC_CR_ADCAL;
  }
  if (g_saw_adcal && (host_adc1_regs.CR & ADC_CR_ADEN)) {
    host_adc1_regs.ISR |= ADC_ISR_ADRDY;
  }
  return &host_adc1_regs;
}

#define ADC1 (host_vna_adc())
#define ADC  (&host_adc_common_regs)
#define ADC1_COMP_IRQn 12
#define STM32_EXT_EXTI21_22_IRQ_PRIORITY 3
static inline void rccEnableADC1(bool lp) { (void)lp; }
static inline void nvicEnableVector(int irq, int prio) { (void)irq; (void)prio; }
void handle_touch_interrupt(void) {}
#define OSAL_IRQ_HANDLER(n) void n(void)
#define OSAL_IRQ_PROLOGUE()
#define OSAL_IRQ_EPILOGUE()

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wint-to-pointer-cast"
#pragma GCC diagnostic ignored "-Wunused-function"
#include "../../NANOVNA_STM32_F072/adc_v1.c"
#pragma GCC diagnostic pop

#define CHECK(cond) \
  do { \
    if (!(cond)) { \
      fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
      exit(1); \
    } \
  } while (0)

// -------- Host stubs for firmware globals & peripherals --------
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
uint8_t operation_requested = 0;
const uint8_t x5x7_bits[256 * 8] = {0};
const uint8_t x6x10_bits[256 * 10] = {0};

static char g_shell_out[8192];
static size_t g_shell_out_len = 0;
static bool g_capture_cell_float = false;
static double g_last_cell_float = 0.0;
static int g_cell_printf_calls = 0;

static int g_reset_dsp_calls = 0;
static int g_dsp_proc_calls = 0;
static bool g_drive_i2s_in_wfi = false;
static int g_i2s_callbacks = 0;
static int g_wfi_calls = 0;
static audio_sample_t g_sample_fill_base = 100;

static void reset_shell_out(void) {
  g_shell_out_len = 0;
  g_shell_out[0] = '\0';
}

int chvprintf(BaseSequentialStream *chp, const char *fmt, va_list ap) {
  (void)chp;
  va_list ap_copy;
  va_copy(ap_copy, ap);
  if (g_capture_cell_float) {
    g_last_cell_float = va_arg(ap_copy, double);
    g_cell_printf_calls++;
    va_end(ap_copy);
    return 1;
  }
  va_end(ap_copy);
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

int chvprintf_lcd(BaseSequentialStream *chp, const char *fmt, va_list ap) {
  return chvprintf(chp, fmt, ap);
}

void initI2S(void *buffer, uint16_t count) { (void)buffer; (void)count; }
void initPal(void) {}
void i2c_set_timings(uint32_t t) { (void)t; }
void i2c_start(void) {}
void tlv320aic3204_init(void) {}
void tlv320aic3204_select(uint8_t ch) { (void)ch; }
void si5351_init(void) {}
int si5351_set_frequency(uint32_t f, uint8_t p) { (void)f; (void)p; return 0; }
void si5351_set_frequency_offset(int32_t o) { (void)o; }
void si5351_set_power(uint8_t p) { (void)p; }
void si5351_set_tcxo(uint32_t x) { (void)x; }
uint32_t si5351_get_harmonic_lvl(uint32_t freq) { (void)freq; return 0; }
void rtc_init(void) {}
void rtc_set_cal(float ppm) { (void)ppm; }
void rtc_set_time(uint32_t dr, uint32_t tr) { (void)dr; (void)tr; }
int flash_erase_pages(uint32_t addr, uint32_t sz) { (void)addr; (void)sz; return 0; }
int flash_program_half_word_buffer(uint16_t *dst, uint16_t *data, uint16_t size) {
  (void)dst; (void)data; (void)size;
  return 0;
}

void vna_sincosf(float angle, float *s, float *c) {
  float rad = angle * 6.283185307179586f;
  *s = sinf(rad);
  *c = cosf(rad);
}
float vna_expf(float x) { return expf(x); }
float vna_logf(float x) { return logf(x); }
float vna_log10f_x_10(float x) { return 10.0f * log10f(x); }
float vna_atan2f_deg(float y, float x) { return atan2f(y, x) * (180.0f / 3.14159265358979323846f); }
float vna_sqrtf(float x) { return sqrtf(x); }
float vna_cbrtf(float x) { return cbrtf(x); }
void fft(float array[][2], const uint8_t dir) { (void)array; (void)dir; }
void calculate_gamma(float *gamma) { gamma[0] = 0.0f; gamma[1] = 0.0f; }
void fetch_amplitude(float *gamma) { calculate_gamma(gamma); }
void fetch_amplitude_ref(float *gamma) { calculate_gamma(gamma); }
void reset_dsp_accumerator(void) { g_reset_dsp_calls++; }
void dsp_process(audio_sample_t *capture, size_t length) { (void)capture; (void)length; g_dsp_proc_calls++; }

void lcd_init(void) {}
void lcd_clear_screen(void) {}
void lcd_fill(int x, int y, int w, int h) { (void)x; (void)y; (void)w; (void)h; }
void lcd_bulk(int x, int y, int w, int h) { (void)x; (void)y; (void)w; (void)h; }
void (lcd_bulk_continue)(int x, int y, int w, int h) { (void)x; (void)y; (void)w; (void)h; }
pixel_t *(lcd_get_cell_buffer)(void) { return spi_buffer; }
void lcd_bulk_finish(void) {}
void lcd_blitBitmap(uint16_t x, uint16_t y, uint16_t width, uint16_t height, const uint8_t *bitmap) {
  (void)x; (void)y; (void)width; (void)height; (void)bitmap;
}
int lcd_printf(int x, int y, const char *fmt, ...) { (void)x; (void)y; (void)fmt; return 0; }
void lcd_read_memory(int x, int y, int w, int h, uint16_t *out) { (void)x; (void)y; (void)w; (void)h; (void)out; }
void lcd_set_background(uint16_t bg) { (void)bg; }
void lcd_set_colors(uint16_t fg, uint16_t bg) { (void)fg; (void)bg; }
void lcd_set_foreground(uint16_t fg_idx) { (void)fg_idx; }
void lcd_set_font(int type) { (void)type; }
void lcd_set_flip(bool flip) { (void)flip; }

void ui_init(void) {}
void ui_process(void) {}
void ui_enter_dfu(void) {}
void ui_touch_cal_exec(void) {}
void ui_touch_draw_test(void) {}
void ui_message_box(const char *h, const char *t, uint32_t d) { (void)h; (void)t; (void)d; }
void apply_VNA_mode(uint16_t idx, vna_mode_ops op) { (void)idx; (void)op; }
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

extern inline freq_t get_sweep_frequency(uint16_t type);
extern inline uint32_t get_backup_data32(uint16_t id);
extern inline void set_backup_data32(uint16_t id, uint32_t data);

void host_wfi_hook(void) {
  g_wfi_calls++;
  if (!g_drive_i2s_in_wfi) {
    if (wait_count)
      wait_count = 0;
    return;
  }
  if (g_wfi_calls > 64) {
    fprintf(stderr, "FAIL: WFI safety limit exceeded (wait_count=%u dump_len=%d)\n",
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
  sweep_mode = SWEEP_ENABLE;
  wait_count = 0;
  dsp_wait_reset = 0;
  dump_len = 0;
  dump_buffer = NULL;
  dump_selection = 0;
  g_capture_cell_float = false;
  g_last_cell_float = 0.0;
  g_cell_printf_calls = 0;
  g_reset_dsp_calls = 0;
  g_dsp_proc_calls = 0;
  g_drive_i2s_in_wfi = false;
  g_i2s_callbacks = 0;
  g_wfi_calls = 0;
  update_frequencies();
  reset_shell_out();
}

// -------- Test 1: SYN-11 delta marker uses index_ref --------
static void test_syn11_delta_marker_ref_index(void) {
  reset_host_state();
  set_sweep_points(21);
  set_sweep_frequency(ST_START, 1000000u);
  set_sweep_frequency(ST_STOP, 21000000u);

  // Use TRC_Ls (frequency-dependent) and TRC_DELAY (neighbor & endpoint dependent)
  trace[0].enabled = true;
  trace[0].channel = 0;
  for (int i = 0; i < 21; i++) {
    // Non-trivial S11 and phase progression so each index gives a distinct value
    measured[0][i][0] = 0.1f + 0.03f * (float)i;
    measured[0][i][1] = 0.2f + 0.02f * (float)(i * i % 7);
  }

  // Case A: TRC_Ls at index=1, index_ref=9
  trace[0].type = TRC_Ls;
  get_value_cb_t cb_ls = trace_info_list[TRC_Ls].get_value_cb;
  float v_active = cb_ls(1, measured[0][1]);
  float v_ref_good = cb_ls(9, measured[0][9]);
  float v_ref_bad  = cb_ls(1, measured[0][9]); // pre-fix bug passed active index!
  CHECK(fabsf(v_ref_good - v_ref_bad) > 1e-12f);

  g_capture_cell_float = true;
  trace_print_value_string(0, 0, 0, 1, 9);
  g_capture_cell_float = false;
  CHECK(g_cell_printf_calls == 1);
  CHECK(fabs(g_last_cell_float - (double)(v_active - v_ref_good)) < 1e-12);
  CHECK(fabs(g_last_cell_float - (double)(v_active - v_ref_bad)) > 1e-12);

  // Case B: TRC_DELAY at index=0 (endpoint), index_ref=5 (interior neighbor spacing)
  trace[0].type = TRC_DELAY;
  get_value_cb_t cb_gd = trace_info_list[TRC_DELAY].get_value_cb;
  float gd_active = cb_gd(0, measured[0][0]);
  float gd_ref_good = cb_gd(5, measured[0][5]);
  float gd_ref_bad  = cb_gd(0, measured[0][5]); // wrong aperture + would read negative index if interior!
  CHECK(fabsf(gd_ref_good - gd_ref_bad) > 1e-12f);

  g_cell_printf_calls = 0;
  g_capture_cell_float = true;
  trace_print_value_string(0, 0, 0, 0, 5);
  g_capture_cell_float = false;
  CHECK(g_cell_printf_calls == 1);
  CHECK(fabs(g_last_cell_float - (double)(gd_active - gd_ref_good)) < 1e-12);
  CHECK(fabs(g_last_cell_float - (double)(gd_active - gd_ref_bad)) > 1e-12);

  printf("PASS: SYN-11 delta marker computes reference value with index_ref\n");
}

// -------- Test 2: SYN-12 search_peak_value endpoint assignment --------
static float s_ramp_vals[101];
static float ramp_get(uint16_t idx) { return s_ramp_vals[idx]; }

static void test_syn12_search_peak_endpoint(void) {
  reset_host_state();
  set_sweep_points(21);
  CHECK(sweep_points == 21u);

  // Monotonically rising ramp -> max peak is at sweep_points - 1 (20)
  for (int i = 0; i < 21; i++)
    s_ramp_vals[i] = (float)(i * 2 - 5);
  uint16_t xp = 0;
  float ymax = search_peak_value(&xp, ramp_get, MEASURE_SEARCH_MAX);
  CHECK(xp == 20u);
  CHECK(ymax == 35.0f);

  // Min peak on rising ramp is at index 0
  xp = 99u;
  float ymin = search_peak_value(&xp, ramp_get, MEASURE_SEARCH_MIN);
  CHECK(xp == 0u);
  CHECK(ymin == -5.0f);

  // Monotonically falling ramp -> max at 0, min at sweep_points - 1 (20)
  for (int i = 0; i < 21; i++)
    s_ramp_vals[i] = (float)(30 - i);
  xp = 5u;
  ymax = search_peak_value(&xp, ramp_get, MEASURE_SEARCH_MAX);
  CHECK(xp == 0u);
  CHECK(ymax == 30.0f);
  xp = 0u;
  ymin = search_peak_value(&xp, ramp_get, MEASURE_SEARCH_MIN);
  CHECK(xp == 20u);
  CHECK(ymin == 10.0f);

  // Interior peak at index 4
  for (int i = 0; i < 21; i++)
    s_ramp_vals[i] = (float)(-abs(i - 4));
  xp = 0u;
  ymax = search_peak_value(&xp, ramp_get, MEASURE_SEARCH_MAX);
  CHECK(xp == 4u);
  CHECK(fabsf(ymax - 0.0f) < 1e-6f);

  // Caller test A: prepare_series(MEASURE_SERIES_XTAL) with falling |S21| (min at sweep_points - 1)
  // Must NOT report false Fp = stop frequency and must NOT move marker 3!
  reset_host_state();
  set_sweep_points(21);
  set_sweep_frequency(ST_START, 1000000u);
  set_sweep_frequency(ST_STOP, 21000000u);
  for (int i = 0; i < 21; i++) {
    measured[1][i][0] = 0.9f - 0.04f * (float)i;
    measured[1][i][1] = 0.0f;
  }
  markers[3].enabled = true;
  markers[3].index = 7;
  markers[3].frequency = getFrequency(7);
  markers[0].enabled = true;
  markers[0].index = 5;
  s21_measure->freq = 123u;
  s21_measure->freq1 = 456u;
  prepare_series(MEASURE_SERIES_XTAL, 0);
  CHECK(s21_measure->freq == 0u);
  CHECK(s21_measure->freq1 == 0u);
  CHECK(markers[3].index == 7);
  CHECK(markers[0].index == 5);

  // Caller test B: prepare_series(MEASURE_SERIES_LC) with rising |S21| (peak at sweep_points - 1)
  for (int i = 0; i < 21; i++) {
    measured[1][i][0] = 0.1f + 0.04f * (float)i;
    measured[1][i][1] = 0.0f;
  }
  prepare_series(MEASURE_SERIES_LC, 0);
  CHECK(s21_measure->freq == 0u);
  CHECK(markers[0].index == 5);

  // Caller test C: prepare_filter with max at sweep_points - 1 (>= -50 dB) sets fmax = stop, marker 0 = 20, f_center = 0
  reset_host_state();
  set_sweep_points(21);
  set_sweep_frequency(ST_START, 1000000u);
  set_sweep_frequency(ST_STOP, 21000000u);
  for (int i = 0; i < 21; i++) {
    measured[1][i][0] = 0.1f + 0.045f * (float)i; // ~ -20 dB rising to 0 dB at index 20
    measured[1][i][1] = 0.0f;
  }
  memset(measure_memory, 0, sizeof(measure_memory));
  markers[0].enabled = true;
  markers[0].index = 3;
  prepare_filter(0, 0);
  CHECK(s21_filter->vmax >= S21_MEASURE_FILTER_THRESHOLD);
  CHECK(s21_filter->fmax == getFrequency(20));
  CHECK(markers[0].index == 20);
  CHECK(s21_filter->f_center == 0.0f);

  // Negative control: without `|| xp >= sweep_points - 1`, falling |S21| sets xp = 20 (!= 0)
  // which would bypass `if (xp == 0) return;` in analysis_xtalseries/analysis_lcseries.
  for (int i = 0; i < 21; i++) {
    measured[1][i][0] = 0.9f - 0.04f * (float)i;
    measured[1][i][1] = 0.0f;
  }
  xp = 0u;
  search_peak_value(&xp, s21pow2, MEASURE_SEARCH_MIN);
  CHECK(xp == 20u && xp != 0u);

  printf("PASS: SYN-12 search_peak_value + lcseries/xtalseries/filter caller guards\n");
}

// -------- Test 3: SYN-13 group-delay aperture & zero-span / 1-pt guard --------
static uint32_t groupdelay_buggy_deltaf(uint32_t span, uint16_t points, int top, int bottom) {
  return span / ((points - 1) / (top - bottom));
}

static void test_syn13_groupdelay_aperture(void) {
  const uint16_t ns[] = {21u, 52u, 101u};
  const uint32_t span = 100000000u; // 100 MHz -> for n=52, 51/2 truncated to 25 (2% error in pre-fix)
  const float angle_deg = 18.0f;
  const float rad = angle_deg * (3.14159265358979323846f / 180.0f);

  for (size_t k = 0; k < sizeof(ns) / sizeof(ns[0]); k++) {
    reset_host_state();
    set_sweep_points(ns[k]);
    set_sweep_frequency(ST_CENTER, 500000000u);
    set_sweep_frequency(ST_SPAN, span);

    // Interior index i = 5: phase[4] = -angle/2, phase[6] = +angle/2 => v/w has phase -angle
    // Wait: groupdelay(v, w) computes atan2f_deg(w[0]*v[1] - w[1]*v[0], ...) = arg(v) - arg(w)
    // Wait: arg(v) - arg(w) = -delta_phi when v = e^{j*phi0}, w = e^{j*(phi0 - rad)} => +angle_deg
    float arr[101][2] = {{0}};
    arr[4][0] = 1.0f;
    arr[4][1] = 0.0f;
    arr[6][0] = cosf(-rad);
    arr[6][1] = sinf(-rad);

    float gd = groupdelay_from_array(5, arr[5]);
    float expected_aperture = 2.0f * (float)span / (float)(ns[k] - 1);
    float expected_gd = angle_deg / (360.0f * expected_aperture);
    CHECK(fabsf(gd - expected_gd) <= expected_gd * 1e-5f);

    if (ns[k] == 52u) {
      // Negative control: integer (51/2 = 25) vs exact 25.5 aperture gives ~2% error
      uint32_t buggy_df = groupdelay_buggy_deltaf(span, ns[k], 1, -1);
      float buggy_gd = angle_deg / (360.0f * (float)buggy_df);
      CHECK(fabsf(buggy_gd - expected_gd) / expected_gd > 0.015f);
    }
  }

  // Zero-span and 1-point guards return 0.0f (never Inf/NaN or div-by-zero)
  reset_host_state();
  set_sweep_points(51);
  set_sweep_frequency(ST_CENTER, 100000000u);
  set_sweep_frequency(ST_SPAN, 0u);
  float pt[3][2] = {{1.0f, 0.0f}, {1.0f, 0.0f}, {0.0f, 1.0f}};
  CHECK(groupdelay_from_array(1, pt[1]) == 0.0f);
  CHECK(groupdelay(pt[0], pt[2], 0.0f) == 0.0f);

  sweep_points = 1;
  CHECK(groupdelay_from_array(0, pt[0]) == 0.0f);

  printf("PASS: SYN-13 groupdelay_from_array preserves 2*span/(n-1) aperture and guards span=0/n=1\n");
}

// -------- Test 4: SYN-14 marker round-trip across check2.py 6 grids --------
static int marker_drift_buggy_trunc(freq_t start, freq_t stop, uint16_t points) {
  set_sweep_points(points);
  set_sweep_frequency(ST_START, start);
  set_sweep_frequency(ST_STOP, stop);
  int moved = 0;
  for (int i = 1; i < points - 1; i++) {
    freq_t f = getFrequency(i);
    int idx = i;
    for (int iter = 0; iter < 10; iter++) {
      float r = ((float)(f - start)) / (stop - start);
      idx = (int)(r * (points - 1));
      f = getFrequency(idx);
    }
    if (idx != i)
      moved++;
  }
  return moved;
}

static void test_syn14_marker_round_trip(void) {
  static const struct {
    freq_t start;
    freq_t stop;
    uint16_t points;
  } grids[] = {
    {  50000u,  900000000u, 101u},
    {    600u, 2000000000u, 101u},
    {1000000u,   30000000u, 101u},
    {  50000u,  900000000u,  51u},
    { 100000u,  100020000u,  21u},
    {    600u, 2000000000u,  21u},
  };

  for (size_t g = 0; g < sizeof(grids) / sizeof(grids[0]); g++) {
    reset_host_state();
    set_sweep_points(grids[g].points);
    set_sweep_frequency(ST_START, grids[g].start);
    set_sweep_frequency(ST_STOP, grids[g].stop);
    update_frequencies();

    for (int i = 0; i < grids[g].points; i++) {
      markers[0].enabled = true;
      markers[0].index = i;
      markers[0].frequency = getFrequency(i);
      for (int round = 0; round < 10; round++) {
        update_frequencies();
      }
      CHECK(markers[0].index == i);
      CHECK(markers[0].frequency == getFrequency(i));
    }
  }

  // Negative control: truncating update drifts on 50 kHz..900 MHz (101 pts)
  reset_host_state();
  CHECK(marker_drift_buggy_trunc(50000u, 900000000u, 101u) > 0);

  // Edge case: points == 1 with marker frequency near start/stop must not divide by zero
  reset_host_state();
  sweep_points = 1;
  set_sweep_frequency(ST_START, 100000000u);
  set_sweep_frequency(ST_STOP, 100000000u);
  markers[0].frequency = 100000000u;
  update_marker_index(100000000u, 100000000u, 1);
  CHECK(markers[0].index == 0);

  printf("PASS: SYN-14 0 marker drift over 10x update_frequencies across all 6 check2.py grids\n");
}

// -------- Test 5: SYN-15 cmd_edelay parses argv[1] --------
static void test_syn15_cmd_edelay(void) {
  reset_host_state();
  char s11[] = "s11", s21[] = "s21", v1[] = "100", v2[] = "250", v_pos[] = "75", v_p[] = "100p";

  // edelay s11 100 -> channel 0 == 100 ps (100e-12 s)
  char *a1[2] = {s11, v1};
  cmd_edelay(2, a1);
  CHECK(fabsf(current_props._electrical_delay[0] - 100e-12f) < 1e-16f);
  CHECK(current_props._electrical_delay[1] == 0.0f);

  // edelay s21 250 -> channel 1 == 250 ps (250e-12 s)
  char *a2[2] = {s21, v2};
  cmd_edelay(2, a2);
  CHECK(fabsf(current_props._electrical_delay[1] - 250e-12f) < 1e-16f);
  CHECK(fabsf(current_props._electrical_delay[0] - 100e-12f) < 1e-16f);

  // Suffix form parsed from argv[1] (100p -> 100e-12 * 1e-12 = 1e-22 s, distinct from 0.0f)
  char *a_p[2] = {s21, v_p};
  cmd_edelay(2, a_p);
  CHECK(current_props._electrical_delay[1] > 0.0f);
  CHECK(fabsf(current_props._electrical_delay[1] - 100e-24f) < 1e-28f);

  // Restore s21 to 250 ps, then check positional 1-arg form sets channel 0
  cmd_edelay(2, a2);
  char *a3[1] = {v_pos};
  cmd_edelay(1, a3);
  CHECK(fabsf(current_props._electrical_delay[0] - 75e-12f) < 1e-16f);

  // Query form `edelay s21` preserves stored S21 delay and prints it
  reset_shell_out();
  char *a4[1] = {s21};
  cmd_edelay(1, a4);
  CHECK(fabsf(current_props._electrical_delay[1] - 250e-12f) < 1e-16f);
  CHECK(fabsf(strtof(g_shell_out, NULL) - 250.0f) < 1e-3f);

  // Negative control: my_atof(argv[0]) on "s11"/"s21" evaluates to 0.0f
  CHECK(my_atof(s11) == 0.0f);
  CHECK(my_atof(s21) == 0.0f);

  printf("PASS: SYN-15 cmd_edelay s11|s21 parses argv[1] instead of argv[0]\n");
}

// -------- Test 6: SYN-16 cal_collect preserves bandwidth > 255 --------
static void test_syn16_cal_collect_bandwidth(void) {
  const uint16_t bws[] = {BANDWIDTH_100, 300u, 511u};
  for (size_t i = 0; i < sizeof(bws) / sizeof(bws[0]); i++) {
    reset_host_state();
    set_sweep_points(11);
    config._bandwidth = bws[i];
    cal_collect(CAL_LOAD);
    CHECK(config._bandwidth == bws[i]);
    if (bws[i] > 255u) {
      // Negative control: uint8_t truncation would leave (bw & 0xFF) != bw
      uint8_t trunc_bw = (uint8_t)bws[i];
      CHECK((uint16_t)trunc_bw != bws[i]);
    }
  }
  printf("PASS: SYN-16 cal_collect preserves uint16_t bandwidth (300, 511)\n");
}

// -------- Test 7: SYN-34 latched reset threshold + SYN-10 dump compatibility --------
static void test_syn34_dsp_latch(void) {
  // Upward change mid-point: start at bw=1 (latches cnt=3), then change config._bandwidth=100 after cb 1
  reset_host_state();
  config._bandwidth = 1u;
  DSP_START(0u);
  CHECK(wait_count == 3u && dsp_wait_reset == 3u);

  host_systime = ready_time;
  i2s_lld_serve_rx_interrupt(STM32_DMA_ISR_HTIF); // wait=3 >= 3 -> reset_dsp_accumerator()
  CHECK(g_reset_dsp_calls == 1 && g_dsp_proc_calls == 0 && wait_count == 2u);

  // Host raises bandwidth mid-point
  config._bandwidth = 100u;
  i2s_lld_serve_rx_interrupt(STM32_DMA_ISR_TCIF); // wait=2 < 3 -> must NOT reset!
  i2s_lld_serve_rx_interrupt(STM32_DMA_ISR_HTIF); // wait=1 < 3 -> must NOT reset!
  CHECK(g_reset_dsp_calls == 1);
  CHECK(g_dsp_proc_calls == 2);
  CHECK(wait_count == 0u);

  // Downward change mid-point: start at bw=4 (latches cnt=6), drop to bw=0 after cb 1
  reset_host_state();
  config._bandwidth = 4u;
  DSP_START(0u);
  i2s_lld_serve_rx_interrupt(STM32_DMA_ISR_HTIF); // wait=6 >= 6 -> reset
  config._bandwidth = 0u;
  for (int k = 0; k < 5; k++)
    i2s_lld_serve_rx_interrupt((k & 1) ? STM32_DMA_ISR_HTIF : STM32_DMA_ISR_TCIF);
  CHECK(g_reset_dsp_calls == 1);
  CHECK(g_dsp_proc_calls == 5);
  CHECK(wait_count == 0u);

  // Verify SYN-10 cmd_dump still completes cleanly at bw 0, 1, 300
  const uint16_t dump_bws[] = {0u, 1u, 300u};
  for (size_t i = 0; i < sizeof(dump_bws) / sizeof(dump_bws[0]); i++) {
    reset_host_state();
    config._bandwidth = dump_bws[i];
    g_drive_i2s_in_wfi = true;
    cmd_dump(0, NULL);
    CHECK(dump_len == 0 && wait_count == 0 && g_i2s_callbacks == 4);
  }

  // Negative control: checking unlatched config._bandwidth + 2 after bw raise causes bogus resets
  reset_host_state();
  config._bandwidth = 1u;
  DSP_START(0u);
  config._bandwidth = 100u;
  CHECK((uint16_t)(config._bandwidth + 2u) > wait_count); // unlatched check would reset on wait=2!

  printf("PASS: SYN-34 DSP reset threshold latched across mid-point bw changes (SYN-10 intact)\n");
}

// -------- Test 8: SYN-36 adc_v1.c ADDIS disable sequence --------
static void test_syn36_adc_init(void) {
  // Case A: ADEN set, ADSTART clear -> writes ADC_CR_ADDIS (not ~ADC_CR_ADDIS)
  memset(&host_adc1_regs, 0, sizeof(host_adc1_regs));
  memset(&host_adc_common_regs, 0, sizeof(host_adc_common_regs));
  host_adc1_regs.CR = ADC_CR_ADEN;
  g_cr_on_adstp = g_cr_on_addis = 0;
  g_saw_adstp = g_saw_addis = g_saw_adcal = false;
  g_adc_poll_guard = 0;

  adc_init();
  CHECK(!g_saw_adstp);
  CHECK(g_saw_addis);
  CHECK(g_saw_adcal);
  CHECK((g_cr_on_addis & ~(ADC_CR_ADEN | ADC_CR_ADDIS)) == 0u);
  CHECK((g_cr_on_addis & ADC_CR_ADDIS) == ADC_CR_ADDIS);
  CHECK((host_adc1_regs.CR & ADC_CR_ADEN) == ADC_CR_ADEN);
  CHECK((host_adc_common_regs.CCR & (ADC_CCR_VREFEN | ADC_CCR_VBATEN)) == (ADC_CCR_VREFEN | ADC_CCR_VBATEN));

  // Case B: both ADEN and ADSTART set -> stops conversion with ADSTP first, then disables via ADDIS
  memset(&host_adc1_regs, 0, sizeof(host_adc1_regs));
  host_adc1_regs.CR = ADC_CR_ADEN | ADC_CR_ADSTART;
  g_cr_on_adstp = g_cr_on_addis = 0;
  g_saw_adstp = g_saw_addis = g_saw_adcal = false;
  g_adc_poll_guard = 0;

  adc_init();
  CHECK(g_saw_adstp);
  CHECK((g_cr_on_adstp & ~(ADC_CR_ADEN | ADC_CR_ADSTART | ADC_CR_ADSTP)) == 0u);
  CHECK(g_saw_addis);
  CHECK((g_cr_on_addis & ~(ADC_CR_ADEN | ADC_CR_ADDIS)) == 0u);

  // Negative control: buggy ~ADC_CR_ADDIS leaves ADDIS=0 and corrupts ADCAL/ADSTP/ADSTART/reserved bits
  uint32_t buggy_cr = ADC_CR_ADEN | (~ADC_CR_ADDIS);
  CHECK((buggy_cr & ADC_CR_ADDIS) == 0u);
  CHECK((buggy_cr & (ADC_CR_ADCAL | ADC_CR_ADSTP | ADC_CR_ADSTART)) != 0u);

  printf("PASS: SYN-36 adc_init disables ADC via ADC_CR_ADDIS cleanly\n");
}

// -------- Test 9: Optional my_atof exponent clamp & overflow guard --------
static void test_my_atof_exponent_clamp(void) {
  CHECK(fabsf(my_atof("100M") - 100e6f) < 1.0f);
  CHECK(fabsf(my_atof("2.5E-9") - 2.5e-9f) < 1e-14f);
  CHECK(fabsf(my_atof("1.25e+3") - 1250.0f) < 1e-4f);
  CHECK(fabsf(my_atof("-3,5k") + 3500.0f) < 1e-3f);

  // Huge positive and negative exponents must terminate safely without signed overflow UB
  float hi = my_atof("1e1000000");
  float hi2 = my_atof("1e9999999999");
  float lo = my_atof("1e-1000000");
  float lo2 = my_atof("1e-9999999999");
  CHECK(isfinite(hi) && hi > 1e37f);
  CHECK(isfinite(hi2) && hi2 > 1e37f);
  CHECK(lo >= 0.0f && lo < 1e-37f);
  CHECK(lo2 >= 0.0f && lo2 < 1e-37f);

  printf("PASS: my_atof clamps large exponents safely without overflow or hang\n");
}

int main(void) {
  test_syn11_delta_marker_ref_index();
  test_syn12_search_peak_endpoint();
  test_syn13_groupdelay_aperture();
  test_syn14_marker_round_trip();
  test_syn15_cmd_edelay();
  test_syn16_cal_collect_bandwidth();
  test_syn34_dsp_latch();
  test_syn36_adc_init();
  test_my_atof_exponent_clamp();
  return 0;
}
