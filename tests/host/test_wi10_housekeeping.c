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

#define CHECK(cond) \
  do { \
    if (!(cond)) { \
      fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
      exit(1); \
    } \
  } while (0)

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
static uint8_t g_host_flash_bin[256] = { 0xA5, 0x5A, 0x11, 0x22 };
#undef FLASH_START_ADDRESS
#undef FLASH_TOTAL_SIZE
#define FLASH_START_ADDRESS ((uintptr_t)g_host_flash_bin)
#define FLASH_TOTAL_SIZE    sizeof(g_host_flash_bin)
#include "../../ui.c"
#pragma GCC diagnostic pop
#undef main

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
pixel_t background_color = 0;
uint8_t touch_cal_status = 0;
int16_t adc_vbat_value = 4000;
const uint8_t x5x7_bits[256 * 8] = {0};
const uint8_t x6x10_bits[256 * 10] = {0};
const uint8_t numfont16x22[20 * 11] = {0};

static msg_t host_stream_put(void *ip, uint8_t b) { (void)ip; (void)b; return MSG_OK; }
static size_t host_stream_write(void *ip, const uint8_t *bp, size_t n) { (void)ip; (void)bp; return n; }
static const HostStreamVMT g_host_stream_vmt = { host_stream_write, NULL, host_stream_put, NULL };
static HostStream g_host_stream = { &g_host_stream_vmt };

static int g_blit_calls = 0;
static int g_lcd_write_calls = 0;
static int g_wfi_calls = 0;

static void reset_lcd_counters(void) {
  g_blit_calls = 0;
  g_lcd_write_calls = 0;
  g_wfi_calls = 0;
}

int lcd_printf(int x, int y, const char *fmt, ...) { (void)x; (void)y; (void)fmt; g_lcd_write_calls++; return 0; }
int lcd_printfV(int x, int y, const char *fmt, ...) { (void)x; (void)y; (void)fmt; g_lcd_write_calls++; return 0; }
void lcd_fill(int x, int y, int w, int h) { (void)x; (void)y; (void)w; (void)h; g_lcd_write_calls++; }
void lcd_bulk(int x, int y, int w, int h) { (void)x; (void)y; (void)w; (void)h; g_lcd_write_calls++; }
void lcd_read_memory(int x, int y, int w, int h, uint16_t *out) { (void)x; (void)y; (void)w; (void)h; (void)out; }
void lcd_blitBitmap(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint8_t *b) {
  (void)x; (void)y; (void)w; (void)h; (void)b;
  g_blit_calls++;
  g_lcd_write_calls++;
}
void (lcd_bulk_continue)(int x, int y, int w, int h) { (void)x; (void)y; (void)w; (void)h; g_lcd_write_calls++; }
pixel_t *(lcd_get_cell_buffer)(void) { return spi_buffer; }
void lcd_bulk_finish(void) {}
void lcd_line(int x0, int y0, int x1, int y1) { (void)x0; (void)y0; (void)x1; (void)y1; g_lcd_write_calls++; }
int lcd_drawchar_size(uint8_t ch, int x, int y, uint8_t s) { (void)ch; (void)x; (void)y; (void)s; g_lcd_write_calls++; return 0; }
void lcd_drawfont(uint8_t ch, int x, int y) { (void)ch; (void)x; (void)y; g_lcd_write_calls++; }
void lcd_init(void) {}
void lcd_clear_screen(void) { g_lcd_write_calls++; }
void lcd_set_foreground(uint16_t fg) { (void)fg; }
void lcd_set_background(uint16_t bg) { (void)bg; }
void lcd_set_colors(uint16_t fg, uint16_t bg) { (void)fg; (void)bg; g_lcd_write_calls++; }
void lcd_set_font(int type) { (void)type; }
void lcd_set_flip(bool f) { (void)f; }
void lcd_drawstring_size(const char *s, int x, int y, uint8_t sz) { (void)s; (void)x; (void)y; (void)sz; g_lcd_write_calls++; }

DSTATUS disk_initialize(BYTE pdrv) { (void)pdrv; return 0; }
FRESULT f_mount(FATFS *fs, const TCHAR *path, BYTE opt) { (void)fs; (void)path; (void)opt; return FR_OK; }
FRESULT f_open(FIL *fp, const TCHAR *path, BYTE mode) { (void)fp; (void)path; (void)mode; return FR_DISK_ERR; }
FRESULT f_read(FIL *fp, void *b, UINT btr, UINT *br) { (void)fp; (void)b; (void)btr; if (br) *br = 0; return FR_DISK_ERR; }
FRESULT f_write(FIL *fp, const void *b, UINT btw, UINT *bw) { (void)fp; (void)b; (void)btw; if (bw) *bw = 0; return FR_DISK_ERR; }
FRESULT f_lseek(FIL *fp, FSIZE_t ofs) { (void)fp; (void)ofs; return FR_DISK_ERR; }
FRESULT f_close(FIL *fp) { (void)fp; return FR_OK; }
FRESULT f_opendir(DIR *dp, const TCHAR *p) { (void)dp; (void)p; return FR_NO_PATH; }
FRESULT f_closedir(DIR *dp) { (void)dp; return FR_OK; }
FRESULT f_readdir(DIR *dp, FILINFO *fno) { (void)dp; (void)fno; return FR_NO_FILE; }
FRESULT f_findnext(DIR *dp, FILINFO *fno) { (void)dp; (void)fno; return FR_NO_FILE; }
FRESULT f_unlink(const TCHAR *p) { (void)p; return FR_OK; }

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

static int16_t g_vbat_raw_hw = 3400;
static int16_t g_vbat_raw_latched = 0;
static systime_t g_vbat_time = 0;
static int g_vbat_adc_hw_samples = 0;

int16_t adc_vbat_read(void) {
  systime_t now = chVTGetSystemTimeX();
  if ((systime_t)(now - g_vbat_time) >= VBAT_MEASURE_INTERVAL) {
    g_vbat_time = now;
    g_vbat_raw_latched = g_vbat_raw_hw;
    g_vbat_adc_hw_samples++;
  }
  if (g_vbat_raw_latched < 100)
    return -1;
  return (int16_t)(g_vbat_raw_latched + (int16_t)config._vbat_offset);
}

void i2c_set_timings(uint32_t t) { (void)t; }
void i2c_start(void) {}
void tlv320aic3204_init(void) {}
void tlv320aic3204_select(uint8_t c) { (void)c; }
void si5351_init(void) {}
void si5351_set_band_mode(uint16_t m) { (void)m; }
int si5351_set_frequency(uint32_t f, uint8_t p) { (void)f; (void)p; return 0; }
void si5351_set_frequency_offset(int32_t o) { (void)o; }
void si5351_set_power(uint8_t p) { (void)p; }
void si5351_set_tcxo(uint32_t x) { (void)x; }
uint32_t si5351_get_harmonic_lvl(uint32_t f) { (void)f; return 0; }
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

void host_wfi_hook(void) {
  g_wfi_calls++;
  wait_count = 0;
}

static void reset_all(int16_t vbat_raw, uint16_t vbat_offset) {
  memset(g_host_flash_props, 0xFF, sizeof(g_host_flash_props));
  shell_stream = (BaseSequentialStream *)&g_host_stream;
  load_default_properties();
  for (int t = 0; t < TRACES_MAX; t++)
    trace[t].enabled = false;
  config._vbat_offset = vbat_offset;
  config._harmonic_freq_threshold = FREQUENCY_THRESHOLD;
  host_systime = 10000;
  g_vbat_raw_hw = vbat_raw;
  g_vbat_raw_latched = 0;
  g_vbat_time = (systime_t)(host_systime - VBAT_MEASURE_INTERVAL - 1);
  g_vbat_adc_hw_samples = 0;
  last_vbat = 0;
  redraw_request = 0;
  sweep_mode = 0;
  shell_function = NULL;
  operation_requested = OP_NONE;
  ui_mode = UI_NORMAL;
  set_area_size(AREA_WIDTH_NORMAL, AREA_HEIGHT_NORMAL);
  reset_lcd_counters();
}

static void test_paused_steady_vbat_stays_quiet(void) {
  reset_all(3400, 450);
  plot_init();
  CHECK(g_blit_calls == 1);

  reset_lcd_counters();
  for (int i = 0; i < 100; i++) {
    host_systime += MS2ST(40); /* 4.0s total < 5s VBAT_MEASURE_INTERVAL */
    thread1_loop_step();
  }
  CHECK(g_wfi_calls == 100);
  CHECK(g_blit_calls == 0);
  CHECK(g_lcd_write_calls == 0);
}

static void test_vbat_change_and_offset_trigger_once(void) {
  reset_all(3400, 450);
  plot_init();
  CHECK(g_blit_calls == 1);

  /* Change raw ADC before 5s elapses: cached reading unchanged -> quiet. */
  reset_lcd_counters();
  g_vbat_raw_hw = 3250;
  for (int i = 0; i < 10; i++) {
    host_systime += MS2ST(100);
    thread1_loop_step();
  }
  CHECK(g_blit_calls == 0);

  /* Advance past 5s interval: exactly one battery icon redraw, then quiet. */
  host_systime += VBAT_MEASURE_INTERVAL;
  thread1_loop_step();
  CHECK(g_blit_calls == 1);
  CHECK(last_vbat == 3700);

  for (int i = 0; i < 50; i++) {
    host_systime += MS2ST(50);
    thread1_loop_step();
  }
  CHECK(g_blit_calls == 1);

  /* Change vbat_offset via shell command: immediate single redraw. */
  reset_lcd_counters();
  char *offset_argv[] = { "0" };
  cmd_vbat_offset(1, offset_argv);
  thread1_loop_step();
  CHECK(g_blit_calls == 1);
  CHECK(last_vbat == 3250);

  for (int i = 0; i < 20; i++)
    thread1_loop_step();
  CHECK(g_blit_calls == 1);
}
static void test_explicit_redraws_work_when_vbat_unchanged(void) {
  reset_all(3400, 450);
  plot_init();
  CHECK(g_blit_calls == 1);

  reset_lcd_counters();
  request_to_redraw(REDRAW_ALL);
  draw_all();
  CHECK(g_blit_calls == 1);

  request_to_redraw(REDRAW_CLRSCR);
  draw_all();
  CHECK(g_blit_calls == 2);

  request_to_redraw(REDRAW_BATTERY);
  draw_all();
  CHECK(g_blit_calls == 3);

  reset_lcd_counters();
  for (int i = 0; i < 20; i++)
    thread1_loop_step();
  CHECK(g_blit_calls == 0);
  CHECK(g_lcd_write_calls == 0);
}

static void test_nonpositive_vbat_stays_quiet(void) {
  /* D2 not installed: adc_vbat_read() returns -1 -> zero redraws. */
  reset_all(50, 450);
  plot_init();
  CHECK(g_blit_calls == 0);

  reset_lcd_counters();
  for (int i = 0; i < 50; i++) {
    host_systime += VBAT_MEASURE_INTERVAL;
    thread1_loop_step();
  }
  CHECK(g_blit_calls == 0);
  CHECK(g_lcd_write_calls == 0);
  CHECK((redraw_request & REDRAW_BATTERY) == 0);

  /* Negative offset drives vbat to <= 0 -> stays quiet, recovers when restored. */
  reset_all(3400, 450);
  plot_init();
  CHECK(g_blit_calls == 1);

  reset_lcd_counters();
  g_vbat_raw_hw = 200;
  config._vbat_offset = (uint16_t)(int16_t)(-200);
  for (int i = 0; i < 20; i++) {
    host_systime += VBAT_MEASURE_INTERVAL;
    thread1_loop_step();
  }
  CHECK(g_blit_calls == 0);
  CHECK(g_lcd_write_calls == 0);
  CHECK(last_vbat == 0);

  g_vbat_raw_hw = 3400;
  config._vbat_offset = 450;
  host_systime += VBAT_MEASURE_INTERVAL;
  thread1_loop_step();
  CHECK(g_blit_calls == 1);
  CHECK(last_vbat == 3850);
}

static void test_area_width_zero_defers_until_restored(void) {
  reset_all(3400, 450);
  plot_init();
  CHECK(g_blit_calls == 1);

  set_area_size(0, AREA_HEIGHT_NORMAL);
  reset_lcd_counters();
  g_vbat_raw_hw = 3100;
  host_systime += VBAT_MEASURE_INTERVAL;
  for (int i = 0; i < 5; i++)
    thread1_loop_step();
  CHECK(g_blit_calls == 0);

  set_area_size(AREA_WIDTH_NORMAL, AREA_HEIGHT_NORMAL);
  thread1_loop_step();
  CHECK(g_blit_calls == 1);
  CHECK(last_vbat == 3550);
}

int main(void) {
  test_paused_steady_vbat_stays_quiet();
  test_vbat_change_and_offset_trigger_once();
  test_explicit_redraws_work_when_vbat_unchanged();
  test_nonpositive_vbat_stays_quiet();
  test_area_width_zero_defers_until_restored();
  printf("test_wi10_housekeeping: PASS\n");
  return 0;
}
