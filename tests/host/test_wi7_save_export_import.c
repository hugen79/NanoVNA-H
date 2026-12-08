#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define HOST_CUSTOM_STREAM_HOOKS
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
static uint8_t g_host_flash_bin[256] = { 0xA5, 0x5A, 0x11, 0x22 };
#undef FLASH_START_ADDRESS
#undef FLASH_TOTAL_SIZE
#define FLASH_START_ADDRESS ((uintptr_t)g_host_flash_bin)
#define FLASH_TOTAL_SIZE    sizeof(g_host_flash_bin)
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
pixel_t background_color = 0;
uint8_t touch_cal_status = 0;
int16_t adc_vbat_value = 4000;
const uint8_t x5x7_bits[256 * 8] = {0};
const uint8_t x6x10_bits[256 * 10] = {0};
const uint8_t numfont16x22[20 * 11] = {0};

static char g_shell_out[16384];
static size_t g_shell_out_len = 0;
static size_t g_write_limit = SIZE_MAX;
static unsigned g_write_calls;
static bool g_select_import_during_tx;
static bool g_change_grid_during_write;
static msg_t host_stream_put(void *ip, uint8_t b) {
  (void)ip;
  if (g_select_import_during_tx) {
    g_select_import_during_tx = false;
    CHECK(direct_command_active);
    browser_key_press(FILE_BUTTON_FILE);
    browser_show_import_retry();
    CHECK(ui_mode == UI_BROWSER && (browser_mode & BROWSER_IMPORT_RETRY));
  }
  if (g_shell_out_len + 1 < sizeof(g_shell_out)) {
    g_shell_out[g_shell_out_len++] = (char)b;
    g_shell_out[g_shell_out_len] = '\0';
  }
  return MSG_OK;
}
static size_t host_stream_write(void *ip, const uint8_t *bp, size_t n) {
  g_write_calls++;
  if (g_shell_out_len >= g_write_limit) return 0;
  if (n > g_write_limit - g_shell_out_len) n = g_write_limit - g_shell_out_len;
  for (size_t i = 0; i < n; i++)
    host_stream_put(ip, bp[i]);
  return n;
}
size_t streamWrite(void *stream, const void *data, size_t size) {
  HostStream *target = stream;
  return target->vmt->write(target, data, size);
}
size_t streamRead(void *stream, void *data, size_t size) {
  (void)stream; (void)data; (void)size;
  return 0;
}
static const HostStreamVMT g_host_stream_vmt = { host_stream_write, NULL, host_stream_put, NULL };
static HostStream g_host_stream = { &g_host_stream_vmt };

static int g_lcd_printf_calls = 0;
static int g_lcd_unsafe_fmt = 0;
static char g_last_lcd_text[256];
static char g_msgbox_hdr[256];
static char g_msgbox_txt[256];
static char g_lcd_log[2048];
static size_t g_lcd_log_len = 0;

static uint8_t g_sd_buf[262144];
static size_t  g_sd_size = 0;
static size_t  g_sd_pos = 0;
static FRESULT g_sd_open_res = FR_OK;
static FRESULT g_sd_write_res = FR_OK;
static FRESULT g_sd_read_res = FR_OK;
static FRESULT g_sd_close_res = FR_OK;
static int     g_sd_short_write_on_call = -1;
static int     g_sd_write_calls = 0;
static int     g_sd_short_read_on_call = -1;
static int     g_sd_error_read_on_call = -1;
static int     g_sd_read_calls = 0;
static int     g_media_limit = -1;
static int     g_mounts, g_unmounts;
static bool    g_rewound, g_import_file_open, g_fault_eof;
static bool    g_probe_admission;
static int     g_flash_writes;
static const char *g_browser_fixture;
static bool    g_dir_entry_returned;

static void reset_sd_mock(void) {
  memset(g_sd_buf, 0, sizeof(g_sd_buf));
  g_sd_size = 0;
  g_sd_pos = 0;
  g_sd_open_res = FR_OK;
  g_sd_write_res = FR_OK;
  g_sd_read_res = FR_OK;
  g_sd_close_res = FR_OK;
  g_sd_short_write_on_call = -1;
  g_sd_write_calls = 0;
  g_sd_short_read_on_call = -1;
  g_sd_error_read_on_call = -1;
  g_sd_read_calls = 0;
  g_media_limit = -1;
  g_mounts = g_unmounts = 0;
  g_rewound = g_import_file_open = g_fault_eof = false;
  g_probe_admission = false;
  g_browser_fixture = NULL;
}

static void sd_load_bytes(const void *data, size_t len) {
  reset_sd_mock();
  CHECK(len <= sizeof(g_sd_buf));
  memcpy(g_sd_buf, data, len);
  g_sd_size = len;
}

static void reset_lcd_capture(void) {
  g_lcd_printf_calls = 0;
  g_lcd_unsafe_fmt = 0;
  g_last_lcd_text[0] = '\0';
  g_msgbox_hdr[0] = '\0';
  g_msgbox_txt[0] = '\0';
  g_lcd_log_len = 0;
  g_lcd_log[0] = '\0';
}

int lcd_printf(int x, int y, const char *fmt, ...) {
  (void)x; (void)y;
  g_lcd_printf_calls++;
  if (strcmp(fmt, "%s") == 0) {
    va_list ap;
    va_start(ap, fmt);
    const char *s = va_arg(ap, const char *);
    snprintf(g_last_lcd_text, sizeof(g_last_lcd_text), "%s", s ? s : "(null)");
    if (g_msgbox_hdr[0] == '\0')
      snprintf(g_msgbox_hdr, sizeof(g_msgbox_hdr), "%s", g_last_lcd_text);
    else
      snprintf(g_msgbox_txt, sizeof(g_msgbox_txt), "%s", g_last_lcd_text);
    size_t add = strlen(g_last_lcd_text);
    if (g_lcd_log_len + add + 2 < sizeof(g_lcd_log)) {
      memcpy(g_lcd_log + g_lcd_log_len, g_last_lcd_text, add);
      g_lcd_log_len += add;
      g_lcd_log[g_lcd_log_len++] = '\n';
      g_lcd_log[g_lcd_log_len] = '\0';
    }
    va_end(ap);
    return (int)strlen(g_last_lcd_text);
  }
  if (strchr(fmt, '%') && strcmp(fmt, "TOUCH %s *") != 0 && strcmp(fmt, "%3d %3d ") != 0)
    g_lcd_unsafe_fmt++;
  return 0;
}
int lcd_printfV(int x, int y, const char *fmt, ...) { (void)x; (void)y; (void)fmt; return 0; }
void lcd_fill(int x, int y, int w, int h) { (void)x; (void)y; (void)w; (void)h; }
void lcd_bulk(int x, int y, int w, int h) { (void)x; (void)y; (void)w; (void)h; }
void lcd_read_memory(int x, int y, int w, int h, uint16_t *out) {
  (void)x; (void)y; (void)h;
  for (int i = 0; i < w; i++)
    out[i] = (uint16_t)(0x1234u + i);
}
void lcd_blitBitmap(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint8_t *b) {
  (void)x; (void)y; (void)w; (void)h; (void)b;
}
void (lcd_bulk_continue)(int x, int y, int w, int h) { (void)x; (void)y; (void)w; (void)h; }
pixel_t *(lcd_get_cell_buffer)(void) { return spi_buffer; }
void lcd_bulk_finish(void) {}
void lcd_line(int x0, int y0, int x1, int y1) { (void)x0; (void)y0; (void)x1; (void)y1; }
int lcd_drawchar_size(uint8_t ch, int x, int y, uint8_t s) { (void)ch; (void)x; (void)y; (void)s; return 0; }
void lcd_drawfont(uint8_t ch, int x, int y) { (void)ch; (void)x; (void)y; }
void lcd_init(void) {}
void lcd_clear_screen(void) {}
void lcd_set_foreground(uint16_t fg) { (void)fg; }
void lcd_set_background(uint16_t bg) { (void)bg; }
void lcd_set_colors(uint16_t fg, uint16_t bg) { (void)fg; (void)bg; }
void lcd_set_font(int type) { (void)type; }
void lcd_set_flip(bool f) { (void)f; }
void lcd_drawstring_size(const char *s, int x, int y, uint8_t sz) { (void)s; (void)x; (void)y; (void)sz; }

DSTATUS disk_initialize(BYTE pdrv) { (void)pdrv; return 0; }
FRESULT f_mount(FATFS *fs, const TCHAR *path, BYTE opt) {
  (void)path; (void)opt;
  if (fs) g_mounts++;
  else {
    g_unmounts++;
    g_import_file_open = false;
  }
  return FR_OK;
}
FRESULT f_open(FIL *fp, const TCHAR *path, BYTE mode) {
  (void)path;
  if (g_sd_open_res != FR_OK) return g_sd_open_res;
  if (g_browser_fixture) g_import_file_open = true;
  if (mode & FA_CREATE_ALWAYS) {
    g_sd_size = 0;
    g_sd_pos = 0;
  } else {
    g_sd_pos = 0;
  }
  fp->obj.objsize = g_sd_size;
  return FR_OK;
}
FRESULT f_read(FIL *fp, void *buff, UINT btr, UINT *br) {
  (void)fp;
  if (g_sd_read_res != FR_OK) { if (br) *br = 0; return g_sd_read_res; }
  if (g_sd_error_read_on_call == g_sd_read_calls) { *br = 0; return FR_DISK_ERR; }
  size_t rem = g_sd_pos < g_sd_size ? g_sd_size - g_sd_pos : 0;
  size_t n = btr < rem ? btr : rem;
  if (g_rewound && g_media_limit >= 0) {
    if (g_probe_admission) {
      g_probe_admission = false;
      char save_slot[] = "save 3";
      VNAShell_executeLine(save_slot);
      CHECK(strstr(g_shell_out, "err: busy") != NULL);
    }
    size_t remaining = (size_t)g_media_limit - g_sd_pos;
    if (n > remaining) {
      n = remaining;
      memcpy(buff, g_sd_buf + g_sd_pos, n);
      g_sd_pos += n;
      *br = (UINT)n;
      return g_fault_eof ? FR_OK : FR_DISK_ERR;
    }
  }
  if (g_sd_short_read_on_call == g_sd_read_calls && n > 0)
    n--;
  g_sd_read_calls++;
  if (n > 0) memcpy(buff, g_sd_buf + g_sd_pos, n);
  g_sd_pos += n;
  if (br) *br = (UINT)n;
  return FR_OK;
}
FRESULT f_write(FIL *fp, const void *b, UINT btw, UINT *bw) {
  (void)fp;
  if (g_change_grid_during_write) {
    g_change_grid_during_write = false;
    char resume[] = "resume";
    char save[] = "save 3";
    VNAShell_executeLine(resume);
    VNAShell_executeLine(save);
  }
  if (g_sd_write_res != FR_OK) { if (bw) *bw = 0; return g_sd_write_res; }
  UINT n = btw;
  if (g_sd_short_write_on_call == g_sd_write_calls && n > 0)
    n--;
  g_sd_write_calls++;
  CHECK(g_sd_pos + n <= sizeof(g_sd_buf));
  if (n > 0) memcpy(g_sd_buf + g_sd_pos, b, n);
  g_sd_pos += n;
  if (g_sd_pos > g_sd_size) g_sd_size = g_sd_pos;
  if (bw) *bw = n;
  return FR_OK;
}
FRESULT f_lseek(FIL *fp, FSIZE_t ofs) {
  (void)fp;
  if (ofs > g_sd_size) return FR_INT_ERR;
  g_rewound = true;
  g_sd_pos = (size_t)ofs;
  return FR_OK;
}
FRESULT f_close(FIL *fp) {
  (void)fp;
  if (g_sd_close_res == FR_OK) g_import_file_open = false;
  return g_sd_close_res;
}
FRESULT f_opendir(DIR *dp, const TCHAR *p) {
  (void)dp; (void)p;
  g_dir_entry_returned = false;
  return g_browser_fixture ? FR_OK : FR_NO_PATH;
}
FRESULT f_closedir(DIR *dp) { (void)dp; return FR_OK; }
FRESULT f_readdir(DIR *dp, FILINFO *fno) {
  (void)dp;
  memset(fno, 0, sizeof(*fno));
  if (g_browser_fixture && !g_dir_entry_returned) {
    snprintf(fno->fname, sizeof(fno->fname), "%s", g_browser_fixture);
    fno->fsize = g_sd_size;
    g_dir_entry_returned = true;
  }
  return FR_OK;
}
FRESULT f_findnext(DIR *dp, FILINFO *fno) { (void)dp; (void)fno; return FR_NO_FILE; }
FRESULT f_unlink(const TCHAR *p) { (void)p; return FR_OK; }

static bool g_inject_sample = false;
static float g_mock_s11[2] = {0.25f, -0.5f};
static float g_mock_s21[2] = {0.125f, 0.375f};
static uint8_t g_current_chan = 0;
static int g_nack_channel = -1;
static int g_sweep_sample_calls = 0;
static int g_stall_after_samples = -1;
static unsigned g_stall_wakes;
static bool g_deliver_dma;
static int g_fft_calls = 0;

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
void tlv320aic3204_select(uint8_t c) {
  if (c == g_nack_channel) rf_i2c_failed = true;
  else g_current_chan = c;
}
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
int flash_program_half_word_buffer(uint16_t *d, uint16_t *s, uint16_t sz) { g_flash_writes++; memcpy(d, s, sz); return 0; }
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
void fft(float array[][2], const uint8_t dir) {
  (void)dir;
  g_fft_calls++;
  for (int i = 0; i < FFT_SIZE; i++) {
    array[i][0] = 9.0f;
    array[i][1] = -9.0f;
  }
}

void host_wfi_hook(void) {
  if (wait_count) {
    CHECK(!g_import_file_open);
    if (g_browser_fixture) CHECK(measurement_io_active);
    if (g_stall_after_samples >= 0 && g_sweep_sample_calls >= g_stall_after_samples) {
      CHECK(++g_stall_wakes < 2000); // catch a return to an unbounded WFI
      return;
    }
    if (g_deliver_dma) {
      // One real DMA interrupt per half-buffer, including callbacks before
      // the synthesizer settling interval expires and all accumulation frames.
      i2s_lld_serve_rx_interrupt(STM32_DMA_ISR_HTIF);
      if (wait_count != 0) return;
    }
    if (g_inject_sample) {
      g_sweep_sample_calls++;
      const float *src = (g_current_chan == 0) ? g_mock_s11 : g_mock_s21;
      acc_ref_s = 0.0f;
      acc_ref_c = 1e6f;
      acc_samp_c = src[0] * 1e6f;
      acc_samp_s = src[1] * 1e6f;
    }
    wait_count = 0;
  }
}

static void reset_shell(void) {
  g_write_limit = SIZE_MAX;
  g_write_calls = 0;
  shell_stream = (BaseSequentialStream *)&g_host_stream;
  g_shell_out_len = 0;
  g_shell_out[0] = '\0';
}

static void reset_host_state(void) {
  load_default_properties();
  reset_shell();
  reset_sd_mock();
  reset_lcd_capture();
  config._vna_mode = 0;
  config._bandwidth = 0;
  config._harmonic_freq_threshold = FREQUENCY_THRESHOLD;
  cal_status = 0;
  lastsaveid = NO_SAVE_SLOT;
  sweep_points = 21u;
  frequency0 = 1000000u;
  frequency1 = 21000000u;
  update_frequencies();
  sweep_mode = 0;
  keyboard_temp = 0;
  ui_mode = UI_NORMAL;
  g_inject_sample = g_deliver_dma = false;
  g_stall_after_samples = -1;
  g_stall_wakes = 0;
  g_sweep_sample_calls = 0;
  g_fft_calls = 0;
  reset_dsp_accumerator();
}

static void test_syn22_data_and_snp_domain_time(void) {
  reset_host_state();

  // NANOVNAH-11: "data" command carries CMD_WAIT_MUTEX and works while paused / after scan
  char cmd_line[] = "data 0";
  const VNAShellCommand *scp = VNAShell_parceLine(cmd_line);
  CHECK(scp != NULL);
  CHECK((scp->flags & CMD_WAIT_MUTEX) != 0);

  measured[0][0][0] = 0.25f;
  measured[0][0][1] = -0.5f;
  cmd_data(shell_nargs - 1, &shell_args[1]);
  CHECK(strstr(g_shell_out, "0.250000000 -0.500000000") != NULL);

  // The paused UI holds a completed time-domain trace. Save takes a fresh frequency sweep.
  reset_host_state();
  props_mode = DOMAIN_TIME;
  g_inject_sample = true;
  g_mock_s11[0] = 0.75f;  g_mock_s11[1] = -0.5f;
  g_mock_s21[0] = 0.125f; g_mock_s21[1] = 0.375f;
  sweep_mode = SWEEP_ENABLE;
  operation_requested = OP_NONE;
  for (int i = 0; i < MARKERS_MAX; i++)
    markers[i].enabled = false;
  thread1_loop_step();
  pause_sweep();
  CHECK(g_sweep_sample_calls == sweep_points * 2 && g_fft_calls == 2);
  CHECK(measured[0][0][0] == 9.0f); // Actual in-place output of the fixture FFT.
  g_mock_s11[0] = 0.25f;
  ui_save_file("td", FMT_S1P_FILE);
  CHECK(g_sweep_sample_calls == sweep_points * 4);
  g_sd_buf[g_sd_size] = '\0';
  CHECK(strstr((const char *)g_sd_buf, "1000000  0.250000000 -0.500000000") != NULL);
  CHECK(strstr((const char *)g_sd_buf, "9.000000000") == NULL);
  // Restore time-domain transform afterward so paused LCD doesn't show raw frequency samples
  CHECK(g_fft_calls == 4 && measured[0][0][0] == 9.0f);
  CHECK((redraw_request & REDRAW_PLOT) != 0);

  // Loading an .s1p and re-saving MUST preserve loaded Touchstone data without running live sweep
  reset_host_state();
  char loaded_s1p[2048];
  size_t lpos = (size_t)snprintf(loaded_s1p, sizeof(loaded_s1p), "# Hz S RI R 50\n");
  for (int i = 0; i < 21; i++)
    lpos += (size_t)snprintf(loaded_s1p + lpos, sizeof(loaded_s1p) - lpos, "%u 0.1 -0.2\n", 1000000u + (uint32_t)i * 1000000u);
  sd_load_bytes(loaded_s1p, lpos);
  FILINFO fno = { .fsize = (FSIZE_t)lpos };
  set_domain_mode(DOMAIN_TIME);
  CHECK(load_snp(fs_file, &fno, FMT_S1P_FILE) == NULL);
  g_inject_sample = true;
  g_mock_s11[0] = 0.8f; g_mock_s11[1] = 0.9f;
  g_sweep_sample_calls = 0;
  ui_save_file("reexport", FMT_S1P_FILE);
  CHECK(g_sweep_sample_calls == 0);
  g_sd_buf[g_sd_size] = '\0';
  CHECK(strstr((const char *)g_sd_buf, "1000000  0.100000000 -0.200000000") != NULL);
  CHECK(strstr((const char *)g_sd_buf, "0.800000000") == NULL);

  ui_save_file("reexport", FMT_S2P_FILE);
  CHECK(g_fft_calls == 0 && (props_mode & DOMAIN_MODE) == DOMAIN_TIME);
  CHECK(fabsf(measured[0][0][0] - 0.1f) < 1e-6f);
  g_sd_buf[g_sd_size] = '\0';
  CHECK(g_sweep_sample_calls == 0);
  CHECK(strstr((char *)g_sd_buf, "1000000  0.100000000 -0.200000000  0.000000000  0.000000000") != NULL);

  // Interrupted/partial sweep (p_sweep < sweep_points) also triggers a full sweep before Touchstone save
  reset_host_state();
  props_mode = DOMAIN_FREQ;
  g_inject_sample = true;
  mark_imported_sweep();
  operation_requested = OP_CONSOLE;
  CHECK(!sweep(true, get_sweep_mask()));
  operation_requested = OP_NONE;
  int partial_samples = g_sweep_sample_calls;
  g_mock_s11[0] = -0.75f; g_mock_s11[1] = 0.25f;
  g_mock_s21[0] = 0.5f;   g_mock_s21[1] = -0.125f;
  ui_save_file("part", FMT_S2P_FILE);
  CHECK(g_sweep_sample_calls == partial_samples + sweep_points * 2);
  g_sd_buf[g_sd_size] = '\0';
  CHECK(strstr((const char *)g_sd_buf, "-0.750000000  0.250000000  0.500000000 -0.125000000") != NULL);
  CHECK(g_fft_calls == 0);
}

static void check_missing_scan_channel(uint8_t format) {
  const char previous[] = "previous file";
  sd_load_bytes(previous, sizeof(previous));
  reset_lcd_capture();
  int samples_before = g_sweep_sample_calls;
  ui_save_file("existing", format);
  CHECK(strcmp(g_msgbox_txt, "Scan lacks channel") == 0);
  CHECK(g_sweep_sample_calls == samples_before);
  CHECK(g_sd_size == sizeof(previous) && memcmp(g_sd_buf, previous, sizeof(previous)) == 0);
}

static void test_scan_capture_channels(void) {
  reset_host_state();
  g_inject_sample = true;
  g_mock_s11[0] = 0.25f;  g_mock_s11[1] = -0.5f;
  g_mock_s21[0] = 0.125f; g_mock_s21[1] = 0.375f;
  char *both[] = {"1000000", "21000000", "21", "7"};
  cmd_scan(4, both);
  CHECK(g_sweep_sample_calls == 42);
  ui_save_file("both", FMT_S2P_FILE);
  CHECK(g_sweep_sample_calls == 42);
  CHECK(strstr((char *)g_sd_buf, "1000000  0.250000000 -0.500000000  0.125000000  0.375000000") != NULL);

  char *scan[] = {"2000000", "42000000", "21", "3"};
  g_mock_s11[0] = 0.5f;
  reset_shell();
  cmd_scan(4, scan);
  CHECK(g_sweep_sample_calls == 63);
  CHECK(strstr(g_shell_out, "2000000 0.500000000 -0.500000000 ") == g_shell_out);
  check_missing_scan_channel(FMT_S2P_FILE);
  reset_shell();
  g_change_grid_during_write = true;
  ui_save_file("reflection", FMT_S1P_FILE);
  CHECK(strcmp(g_shell_out, "err: busy\r\nerr: busy\r\n") == 0);
  CHECK(sweep_points == 21 && getFrequency(20) == 42000000u);
  CHECK(strstr((char *)g_sd_buf, "42000000  0.500000000 -0.500000000") != NULL);
  CHECK(g_sweep_sample_calls == 63);
  CHECK(strstr((char *)g_sd_buf, "2000000  0.500000000 -0.500000000") != NULL);

  scan[3] = "1";
  cmd_scan(4, scan);
  check_missing_scan_channel(FMT_S1P_FILE);
  check_missing_scan_channel(FMT_S2P_FILE);

  // An enhanced S21-only scan also measures S11, but only emits S21 on USB.
  cal_status = CALSTAT_APPLY;
  cal_sweep_points = 21;
  cal_frequency0 = 2000000;
  cal_frequency1 = 42000000;
  cal_eterm_defaults();
  scan[3] = "132"; // binary + S21
  reset_shell();
  cmd_scan(4, scan);
  CHECK(g_sweep_sample_calls == 84);
  CHECK(g_shell_out_len == 4 + 21 * 2 * sizeof(float));
  const uint16_t wire_header[] = {132, 21};
  CHECK(memcmp(g_shell_out, wire_header, sizeof(wire_header)) == 0);
  CHECK(memcmp(g_shell_out + sizeof(wire_header), g_mock_s21, sizeof(g_mock_s21)) == 0);
  check_missing_scan_channel(FMT_S1P_FILE);
  check_missing_scan_channel(FMT_S2P_FILE);
  cal_status |= CALSTAT_ENHANCED_RESPONSE;
  reset_shell();
  cmd_scan(4, scan);
  CHECK(g_sweep_sample_calls == 126);
  CHECK(g_shell_out_len == 4 + 21 * 2 * sizeof(float));
  CHECK(memcmp(g_shell_out, wire_header, sizeof(wire_header)) == 0);
  CHECK(memcmp(g_shell_out + sizeof(wire_header), g_mock_s21, sizeof(g_mock_s21)) == 0);
  ui_save_file("enhanced", FMT_S2P_FILE);
  CHECK(g_sweep_sample_calls == 126);
  CHECK(strstr((char *)g_sd_buf, "2000000  0.500000000 -0.500000000  0.125000000  0.375000000") != NULL);

  // Calibration collected one raw standard. Saving a DUT trace takes a new measurement.
  cal_collect(CAL_OPEN);
  int before = g_sweep_sample_calls;
  g_mock_s11[0] = -0.75f;
  ui_save_file("dut", FMT_S1P_FILE);
  CHECK(g_sweep_sample_calls == before + 2 * sweep_points);
  CHECK(strstr((char *)g_sd_buf, "1000000 -0.750000000 -0.500000000") != NULL);
}

static void test_host_grid_td_export(void) {
  reset_host_state();
  props_mode = DOMAIN_TIME;
  g_inject_sample = true;
  g_mock_s11[0] = g_mock_s11[1] = 0;
  cal_frequency0 = frequency0;
  cal_frequency1 = frequency1;
  cal_sweep_points = sweep_points;
  cal_status = CALSTAT_LOAD | CALSTAT_APPLY;
  cal_eterm_defaults();
  for (int i = 0; i < sweep_points; i++) {
    cal_data[ETERM_ED][i][0] = (float)i;
    cal_data[ETERM_ED][i][1] = 0;
  }

  // The queued scan replaces a just-completed live sweep before its display processing.
  char command[] = "scan 2000000 42000000 21 3";
  const VNAShellCommand *scp = VNAShell_parceLine(command);
  CHECK(scp && scp->sc_function == cmd_scan);
  shell_function = scp->sc_function;
  sweep_mode = SWEEP_ENABLE;
  operation_requested = OP_NONE;
  thread1_loop_step();
  CHECK((sweep_mode & SWEEP_SCAN_GRID) && !(sweep_mode & SWEEP_ENABLE));
  CHECK(g_fft_calls == 0 && g_sweep_sample_calls == 63);
  CHECK(measured[0][0][0] == -1.0f);

  // A frozen host result is still frequency-domain data with the time display selected.
  // Preserve its calibrated samples even if the DUT has since changed.
  g_mock_s11[0] = 0.5f;
  check_missing_scan_channel(FMT_S2P_FILE);
  ui_save_file("td-host", FMT_S1P_FILE);
  CHECK(g_sweep_sample_calls == 63 && g_fft_calls == 0);
  CHECK(strstr((char *)g_sd_buf, "2000000 -1.000000000") != NULL);
  CHECK(measured[0][0][0] == -1.0f && (props_mode & DOMAIN_MODE) == DOMAIN_TIME);

  char *both[] = {"2000000", "42000000", "21", "7"};
  cmd_scan(4, both);
  g_mock_s11[0] = 0.75f;
  ui_save_file("td-host-both", FMT_S2P_FILE);
  CHECK(g_sweep_sample_calls == 105 && g_fft_calls == 0);
  CHECK(strstr((char *)g_sd_buf, "2000000 -0.500000000") != NULL);
  both[3] = "1";
  cmd_scan(4, both);
  check_missing_scan_channel(FMT_S1P_FILE);
}

static void test_export_restores_td_on_io_error(void) {
  for (int failure = 0; failure < 3; failure++) {
    reset_host_state();
    props_mode = DOMAIN_TIME;
    g_inject_sample = true;
    if (failure == 0) g_sd_open_res = FR_DENIED;
    if (failure == 1) g_sd_short_write_on_call = 0;
    if (failure == 2) g_sd_close_res = FR_DISK_ERR;
    ui_save_file("td", FMT_S1P_FILE);
    CHECK(strstr(g_msgbox_txt, "Fail write") != NULL);
    CHECK(g_fft_calls == 2 && (props_mode & DOMAIN_MODE) == DOMAIN_TIME);
    CHECK(g_sweep_sample_calls == 2 * sweep_points);

    // The user disabled the transform while paused; the arrays still contain TD samples.
    props_mode = DOMAIN_FREQ;
    reset_sd_mock();
    ui_save_file("fd", FMT_S1P_FILE);
    CHECK(g_sweep_sample_calls == 4 * sweep_points);
  }
}

static void test_syn25_sd_write_and_close_errors(void) {
  const uint8_t fmts[] = { FMT_S1P_FILE, FMT_S2P_FILE, FMT_BMP_FILE, FMT_TIF_FILE, FMT_CAL_FILE, FMT_BIN_FILE };
  for (size_t i = 0; i < ARRAY_COUNT(fmts); i++) {
    // 1) Short write on first f_write (header/payload)
    reset_host_state();
    g_sd_short_write_on_call = 0;
    CHECK(file_opt[fmts[i]].save(fs_file, fmts[i]) != FR_OK);

    // 2) Short write on second f_write (body/row) when multiple writes occur
    reset_host_state();
    ui_save_file("fail_sw", fmts[i]);
    if (g_sd_write_calls > 1) {
      reset_host_state();
      g_sd_short_write_on_call = 1;
      ui_save_file("fail_sw2", fmts[i]);
      CHECK(strstr(g_msgbox_txt, "Fail write") != NULL);
    }

    // 3) Full writes + f_close failure must report Fail write
    reset_host_state();
    g_sd_close_res = FR_DISK_ERR;
    ui_save_file("fail_cl", fmts[i]);
    CHECK(strstr(g_msgbox_txt, "Fail write") != NULL);

    // 4) Write failure + f_close == FR_OK must NOT clobber write error
    reset_host_state();
    g_sd_short_write_on_call = 0;
    g_sd_close_res = FR_OK;
    ui_save_file("fail_wr", fmts[i]);
    CHECK(strstr(g_msgbox_txt, "Fail write") != NULL);

    // 5) Happy path reports filename
    reset_host_state();
    ui_save_file("goodfile", fmts[i]);
    CHECK(strstr(g_msgbox_txt, "goodfile") != NULL);
  }
}

static int test_chvprintf_lcd_wrap(char *buf, size_t sz, const char *fmt, ...) {
  (void)sz;
  g_shell_out_len = 0;
  g_shell_out[0] = '\0';
  va_list ap;
  va_start(ap, fmt);
  int n = chvprintf_lcd((BaseSequentialStream *)&g_host_stream, fmt, ap);
  va_end(ap);
  size_t copy = g_shell_out_len < sz - 1 ? g_shell_out_len : sz - 1;
  memcpy(buf, g_shell_out, copy);
  buf[copy] = '\0';
  reset_shell();
  return n;
}

static void test_syn29_digit_separator_isolation(void) {
  reset_host_state();
  config._vna_mode = (1u << VNA_MODE_SEPARATOR); // Comma mode enabled
  CHECK(DIGIT_SEPARATOR == ',');

  // LCD paths MUST honor DIGIT_SEPARATOR (',')
  char buf[64];
  plot_printf(buf, sizeof(buf), "%.3f", 1.25);
  CHECK(strcmp(buf, "1,250") == 0);
  test_chvprintf_lcd_wrap(buf, sizeof(buf), "%.3f", 1.25);
  CHECK(strcmp(buf, "1,250") == 0);
  test_chvprintf_lcd_wrap(buf, sizeof(buf), "%.2F", 1.5);
  CHECK(strcmp(buf, "1,5") == 0);

  // Shell data command MUST use '.'
  measured[0][0][0] = 1.25f;
  measured[0][0][1] = -3.75f;
  cmd_data(0, NULL);
  CHECK(strstr(g_shell_out, "1.250000000 -3.750000000") != NULL);
  CHECK(strchr(g_shell_out, ',') == NULL);

  // Touchstone .s1p and .s2p exports MUST use '.'
  mark_imported_sweep();
  measured[1][0][0] = 0.5f;
  measured[1][0][1] = -0.25f;
  ui_save_file("dot_s1p", FMT_S1P_FILE);
  g_sd_buf[g_sd_size] = '\0';
  CHECK(strstr((const char *)g_sd_buf, "1.250000000 -3.750000000") != NULL);
  CHECK(strchr((const char *)g_sd_buf, ',') == NULL);

  ui_save_file("dot_s2p", FMT_S2P_FILE);
  g_sd_buf[g_sd_size] = '\0';
  CHECK(strstr((const char *)g_sd_buf, "1.250000000 -3.750000000  0.500000000 -0.250000000") != NULL);
  CHECK(strchr((const char *)g_sd_buf, ',') == NULL);
}

static void test_syn26_cal_checksum_and_load_cal(void) {
  // 1) save_cal computes magic & checksum; load_cal loads cleanly with NULL
  reset_host_state();
  sweep_points = 51u;
  frequency0 = 5000000u;
  frequency1 = 250000000u;
  cal_status = CALSTAT_ED | CALSTAT_ER | CALSTAT_ES | CALSTAT_APPLY;
  current_props.magic = 0;
  current_props.checksum = 0;
  CHECK(save_cal(fs_file, FMT_CAL_FILE) == FR_OK);
  CHECK(current_props.magic == PROPERTIES_MAGIC);
  CHECK(current_props.checksum == properties_checksum(&current_props));

  properties_t saved_img;
  CHECK(g_sd_size == sizeof(properties_t));
  memcpy(&saved_img, g_sd_buf, sizeof(properties_t));

  reset_host_state();
  sweep_points = 21u;
  frequency0 = 1111111u;
  sd_load_bytes(&saved_img, sizeof(saved_img));
  FILINFO fno = { .fsize = sizeof(properties_t) };
  CHECK(load_cal(fs_file, &fno, FMT_CAL_FILE) == NULL);
  CHECK(sweep_points == 51u);
  CHECK(frequency0 == 5000000u);
  CHECK((cal_status & CALSTAT_APPLY) != 0);

  // 2) Structural errors reject WITHOUT mutating current_props
  reset_host_state();
  sweep_points = 33u;
  frequency0 = 7777777u;

  fno.fsize = sizeof(properties_t) - 1;
  sd_load_bytes(&saved_img, sizeof(saved_img));
  CHECK(load_cal(fs_file, &fno, FMT_CAL_FILE) != NULL);
  CHECK(sweep_points == 33u && frequency0 == 7777777u);

  fno.fsize = sizeof(properties_t);
  properties_t bad = saved_img;
  bad.magic = 0xDEADBEEFu;
  sd_load_bytes(&bad, sizeof(bad));
  CHECK(load_cal(fs_file, &fno, FMT_CAL_FILE) != NULL);
  CHECK(sweep_points == 33u && frequency0 == 7777777u);

  bad = saved_img;
  bad._sweep_points = SWEEP_POINTS_MIN - 1;
  sd_load_bytes(&bad, sizeof(bad));
  CHECK(load_cal(fs_file, &fno, FMT_CAL_FILE) != NULL);
  CHECK(sweep_points == 33u && frequency0 == 7777777u);

  bad = saved_img;
  bad._sweep_points = SWEEP_POINTS_MAX + 1;
  sd_load_bytes(&bad, sizeof(bad));
  CHECK(load_cal(fs_file, &fno, FMT_CAL_FILE) != NULL);
  CHECK(sweep_points == 33u && frequency0 == 7777777u);

  // _cal_sweep_points out of range (even with stale/valid CRC) MUST reject without touching current_props or OOB
  bad = saved_img;
  bad._cal_sweep_points = 4000;
  sd_load_bytes(&bad, sizeof(bad));
  CHECK(load_cal(fs_file, &fno, FMT_CAL_FILE) != NULL);
  CHECK(sweep_points == 33u && frequency0 == 7777777u);

  sd_load_bytes(&saved_img, sizeof(saved_img));
  g_sd_short_read_on_call = 2;
  CHECK(load_cal(fs_file, &fno, FMT_CAL_FILE) != NULL);
  CHECK(sweep_points == 33u && frequency0 == 7777777u);

  // 3) CALSTAT_APPLY stripped when incomplete; eterm defaults reset unset ES/ER/ET on load-only cal (n19)
  bad = saved_img;
  bad._cal_status = CALSTAT_APPLY; // missing ED/ER/ES/ET
  bad.checksum = properties_checksum(&bad);
  sd_load_bytes(&bad, sizeof(bad));
  CHECK(load_cal(fs_file, &fno, FMT_CAL_FILE) == NULL);
  CHECK((cal_status & CALSTAT_APPLY) == 0);

  bad = saved_img;
  bad._cal_sweep_points = 51u;
  bad._cal_status = CALSTAT_ED | CALSTAT_APPLY; // load-only: ES/ER/ET unset
  bad._cal_data[ETERM_ES][0][0] = 7.5f;
  bad._cal_data[ETERM_ER][0][0] = 7.5f;
  bad._cal_data[ETERM_ET][0][0] = 7.5f;
  bad.checksum = properties_checksum(&bad);
  sd_load_bytes(&bad, sizeof(bad));
  CHECK(load_cal(fs_file, &fno, FMT_CAL_FILE) == NULL);
  CHECK(fabsf(cal_data[ETERM_ES][0][0] - 0.0f) < 1e-6f);
  CHECK(fabsf(cal_data[ETERM_ER][0][0] - 1.0f) < 1e-6f);
  CHECK(fabsf(cal_data[ETERM_ET][0][0] - 1.0f) < 1e-6f);

  // 4) PROVISIONAL (NANOVNAH-14): structurally valid legacy bad-CRC .cal loads WITH warning and sanitizes indices
  bad = saved_img;
  bad._current_trace = 99;
  bad._active_marker = 99;
  bad._previous_marker = -99;
  bad._measure = 99;
  bad._trace[0].type = 99;
  bad._trace[0].channel = 9;
  bad._trace[0].smith_format = 99;
  bad._markers[0].index = 999;
  bad.checksum ^= 0x00000001u;
  reset_host_state();
  sd_load_bytes(&bad, sizeof(bad));
  const char *warn = load_cal(fs_file, &fno, FMT_CAL_FILE);
  CHECK(warn != NULL && strstr(warn, "CRC") != NULL);
  CHECK(sweep_points == 51u && frequency0 == 5000000u);
  CHECK(current_props._current_trace == TRACE_INVALID);
  CHECK(current_props._active_marker == MARKER_INVALID);
  CHECK(current_props._previous_marker == MARKER_INVALID);
  CHECK(current_props._measure == MEASURE_NONE);
  CHECK(current_props._trace[0].type == TRC_LOGMAG && current_props._trace[0].enabled == 0);
  CHECK(current_props._trace[0].channel == 0 && current_props._trace[0].smith_format == MS_LIN);
  CHECK(current_props._markers[0].index < sweep_points);
}

static size_t build_snp_text(char *out, size_t cap, int pts, const char *eol,
                             bool trailing_eol, bool s2p, bool non_linear) {
  size_t pos = 0;
  pos += (size_t)snprintf(out + pos, cap - pos, "# Hz S RI R 50%s! comment%s%s", eol, eol, eol);
  for (int i = 0; i < pts; i++) {
    uint32_t f = non_linear ? (1000000u + (uint32_t)(i * i * 10000))
                            : (1000000u + (uint32_t)i * 1000000u + (uint32_t)(i & 1));
    const char *le = (i == pts - 1 && !trailing_eol) ? "" : eol;
    if (s2p)
      pos += (size_t)snprintf(out + pos, cap - pos, "%u 0.1 -0.2 0.3 -0.4 0 0 0 0%s", f, le);
    else
      pos += (size_t)snprintf(out + pos, cap - pos, "%u 0.1 -0.2%s", f, le);
  }
  return pos;
}

static void test_touchstone_units(void) {
  const char *headers[] = {
    "", "# Hz S RI R 50\r\n", "#kHz S ri R 50.0\n", "# mHz s RI R 50\n",
    "# GHz\tS\tRI\tR\t50 ! fixture\n"
  };
  const char *frequencies[] = {"%u000000", "%u000000", "%u000", "%u.000", ".%03u"};
  char file[4096];
  for (size_t unit = 0; unit < ARRAY_COUNT(headers); unit++) {
    reset_host_state();
    size_t len = (size_t)snprintf(file, sizeof(file), "%s", headers[unit]);
    for (unsigned i = 100; i <= 300; i += 10) {
      len += (size_t)snprintf(file + len, sizeof(file) - len, frequencies[unit], i);
      len += (size_t)snprintf(file + len, sizeof(file) - len, " .125 -.25\n");
    }
    FILINFO fno = {.fsize = len};
    sd_load_bytes(file, len);
    CHECK(load_snp(fs_file, &fno, FMT_S1P_FILE) == NULL);
    CHECK(sweep_points == 21);
    for (unsigned i = 0; i < sweep_points; i++) {
      CHECK(getFrequency(i) == 100000000u + 10000000u * i);
      CHECK(measured[0][i][0] == .125f && measured[0][i][1] == -.25f);
    }

    // Re-read actual firmware output, including its header and zero placeholders.
    reset_sd_mock();
    CHECK(save_snp(fs_file, FMT_S2P_FILE) == FR_OK);
    g_sd_pos = 0;
    fno.fsize = g_sd_size;
    CHECK(load_snp(fs_file, &fno, FMT_S2P_FILE) == NULL);
    CHECK(getFrequency(20) == 300000000u && measured[0][20][1] == -.25f);
    CHECK(measured[1][20][0] == 0.0f);
  }
  const char *invalid[] = {
    "# MHz S MA R 50", "# MHz S DB R 50", "# MHz Y RI R 50", "# MHz S RI R 75",
    "# MHz S RI R 50 extra", "# MHz S RI R 50\n# kHz S RI R 50"
  };
  reset_host_state();
  for (size_t i = 0; i < ARRAY_COUNT(invalid); i++) {
    size_t len = (size_t)snprintf(file, sizeof(file), "%s\n", invalid[i]);
    for (unsigned j = 0; j < 21; j++)
      len += (size_t)snprintf(file + len, sizeof(file) - len, "%u 1 0\n", j + 1700);
    FILINFO fno = {.fsize = len};
    sd_load_bytes(file, len);
    CHECK(load_snp(fs_file, &fno, FMT_S1P_FILE) != NULL);
    CHECK(frequency0 == 1000000 && frequency1 == 21000000);
  }
  // A near-linear file can accumulate a large midpoint error under a step-only test.
  size_t len = 0;
  for (unsigned i = 0; i <= 20; i++) {
    unsigned hz = 100000000u + 10000000u * i + 49000u * (i <= 10 ? i : 20 - i);
    len += (size_t)snprintf(file + len, sizeof(file) - len, "%u .5 0\n", hz);
  }
  FILINFO bowed = {.fsize = len};
  sd_load_bytes(file, len);
  measured[0][0][0] = 17.0f;
  CHECK(load_snp(fs_file, &bowed, FMT_S1P_FILE) != NULL);
  CHECK(frequency0 == 1000000 && measured[0][0][0] == 17.0f);
  uint32_t hz;
  CHECK(!snp_scaled_integer("0.1000000001", 9, &hz)); // fractional Hz
  CHECK(!snp_scaled_integer("2.000000001", 9, &hz)); // out of range
  CHECK(!snp_scaled_integer("42949672960000000000", 0, &hz));
  CHECK(snp_scaled_integer("1.999999999", 9, &hz) && hz == 1999999999);
  char low[] = "0.000000001 .5 0";
  snp_state_t st = {.unit_digits = 9};
  CHECK(snp_parse_line(low, FMT_S1P_FILE, false, &st) != NULL);
}

static void open_import(uint8_t format, const char *name) {
  keypad_mode = format;
  file_count = 1;
  browser_mode = 0;
  g_browser_fixture = name;
  browser_open_file(0);
  CHECK(!measurement_io_active && !g_import_file_open);
}

static void test_busy_import_and_first_read_error(void) {
  char file[2048];
  size_t len = build_snp_text(file, sizeof(file), 51, "\n", true, false, false);
  reset_host_state();
  sd_load_bytes(file, len);
  ui_mode = UI_BROWSER;
  file_count = current_page = page_count = 1;
  keypad_mode = FMT_S1P_FILE;
  browser_mode = 0;
  g_browser_fixture = "TEST.S1P";
  measured[0][0][0] = 27.0f;
  g_select_import_during_tx = true;
  char version[] = "version";
  VNAShell_executeLine(version);
  CHECK(!g_select_import_during_tx && !direct_command_active && !measurement_io_active);
  CHECK(g_lcd_printf_calls == 0 && g_sd_read_calls == 0 && !g_import_file_open);
  ui_process();
  CHECK(strstr(g_lcd_log, "Busy. Retry") && !(browser_mode & BROWSER_IMPORT_RETRY));
  CHECK(measured[0][0][0] == 27.0f && !(sweep_mode & SWEEP_ENABLE));
  float before[2][SWEEP_POINTS_MAX][2];
  memcpy(before, measured, sizeof(before));
  properties_t prior_props = current_props;
  g_sd_read_res = FR_DISK_ERR;
  browser_key_press(FILE_BUTTON_FILE);
  CHECK(ui_mode == UI_NORMAL && strstr(g_lcd_log, "Read err"));
  CHECK(!measurement_io_active && !g_import_file_open && g_sweep_sample_calls == 0);
  CHECK(memcmp(measured, before, sizeof(before)) == 0 && !(sweep_mode & SWEEP_ENABLE));
  CHECK(memcmp(&current_props, &prior_props, sizeof(prior_props)) == 0);
  g_sd_read_res = FR_OK;
  open_import(FMT_S1P_FILE, "TEST.S1P");
  CHECK(sweep_points == 51);
}

static void test_snp_media_error_recovery(void) {
  char file[4096];
  size_t len = build_snp_text(file, sizeof(file), 51, "\n", true, false, false);
  const int failures[] = {0, 256, (int)len - 1};
  for (size_t i = 0; i < ARRAY_COUNT(failures); i++) {
    reset_host_state();
    sd_load_bytes(file, len);
    frequency0 = 2000000u;
    frequency1 = 90000000u;
    sweep_points = 45;
    update_frequencies();
    if (i == 1) {
      char *args[] = {"3000000", "47000000", "45", "1"};
      cmd_scan(4, args); // frequency-only temporary grid, configured span remains 2..90 MHz
    }
    p_sweep = sweep_points;
    measured[0][0][0] = 7.0f;
    g_inject_sample = true;
    g_media_limit = failures[i];
    g_fault_eof = (i == 2); // short final read, including a truncated final newline
    g_probe_admission = true;
    int writes = g_flash_writes;
    open_import(FMT_S1P_FILE, "TEST.S1P");
    CHECK(g_flash_writes == writes && g_sd_write_calls == 0);
    CHECK(strstr(g_lcd_log, "Read err") && !g_probe_admission);
    CHECK(getFrequency(0) == (i == 1 ? 3000000u : 2000000u));
    CHECK(getFrequency(44) == (i == 1 ? 47000000u : 90000000u));
    CHECK(!!(sweep_mode & SWEEP_SCAN_GRID) == (i == 1));
    CHECK(sweep_points == 45 && p_sweep == 45 && !(sweep_mode & SWEEP_ENABLE));
    if (i == 0) {
      CHECK(g_sweep_sample_calls == 0 && measured[0][0][0] == 7.0f);
    } else {
      CHECK(strstr(g_lcd_log, "remeasured") && g_sweep_sample_calls == 2 * 45);
      for (unsigned j = 0; j < sweep_points; j++) {
        CHECK(fabsf(measured[0][j][0] - g_mock_s11[0]) < 1e-6f);
        CHECK(fabsf(measured[1][j][1] - g_mock_s21[1]) < 1e-6f);
      }
    }
    g_media_limit = -1;
    open_import(FMT_S1P_FILE, "TEST.S1P");
    CHECK(getFrequency(0) == 1000000u && sweep_points == 51);
  }
}

static void test_frozen_grid_after_partial_snp(void) {
  char file[4096];
  size_t len = build_snp_text(file, sizeof(file), 51, "\n", true, false, false);
  for (int prior_import = 0; prior_import <= 1; prior_import++) {
    reset_host_state();
    set_domain_mode(DOMAIN_TIME);
    g_inject_sample = true;
    if (prior_import) {
      sd_load_bytes(file, len);
      open_import(FMT_S1P_FILE, "PRIOR.S1P");
    } else {
      char *args[] = {"7500000", "7500000", "1", "7"};
      cmd_scan(4, args);
    }
    unsigned points = sweep_points;
    CHECK(points == (prior_import ? 51u : 1u));
    freq_t start = getFrequency(0);
    sd_load_bytes(file, len);
    g_media_limit = 256;
    g_sd_close_res = FR_DISK_ERR; // the failed close retains the file object until unmount
    g_mock_s11[0] = 0.625f; g_mock_s11[1] = -0.25f;
    g_mock_s21[0] = 0.375f; g_mock_s21[1] = -0.5f;
    int samples = g_sweep_sample_calls;
    open_import(FMT_S1P_FILE, "BROKEN.S1P");
    CHECK(g_unmounts == 1 && g_mounts == 1);
    CHECK(strstr(g_lcd_log, "remeasured") && strstr(g_lcd_log, "SD close failed"));
    CHECK(getFrequency(0) == start && sweep_points == points && !(sweep_mode & SWEEP_ENABLE));
    CHECK((props_mode & DOMAIN_MODE) == DOMAIN_TIME && g_fft_calls == 0);
    CHECK(g_sweep_sample_calls == samples + 2 * (int)points);
    for (unsigned i = 0; i < points; i++) {
      CHECK(fabsf(measured[0][i][0] - 0.625f) < 1e-6f && fabsf(measured[1][i][1] + 0.5f) < 1e-6f);
    }
    // A new stimulus would yield different samples. The recovered grid must re-export as held.
    samples = g_sweep_sample_calls;
    g_mock_s11[0] = 0.875f;
    reset_sd_mock();
    ui_save_file("recovered", FMT_S2P_FILE);
    g_sd_buf[g_sd_size] = '\0';
    CHECK(strstr((char *)g_sd_buf, "0.625000000 -0.250000000  0.375000000 -0.500000000"));
    CHECK(g_sweep_sample_calls == samples && g_fft_calls == 0);
  }
}

static void run_queued_command(char *line) {
  reset_shell();
  VNAShell_executeLine(line);
  CHECK(shell_function != NULL);
  thread1_loop_step();
  CHECK(shell_function == NULL);
}

static void test_stalled_import_acquisition(void) {
  for (int fault = 0; fault < 3; fault++) {
    bool cal_file = fault != 0;
    bool partial_cal = fault == 2;
    reset_host_state();
    set_area_size(AREA_WIDTH_NORMAL, AREA_HEIGHT_NORMAL);
    g_inject_sample = true;
    props_mode |= DOMAIN_TIME;
    if (cal_file) {
      properties_t file = current_props;
      file.magic = PROPERTIES_MAGIC;
      file._frequency0 = 4000000;
      file._sweep_points = 45;
      file.checksum = properties_checksum(&file);
      sd_load_bytes(&file, sizeof(file));
      if (partial_cal) g_media_limit = 512;
      sweep_mode |= SWEEP_ENABLE;
    } else {
      char *one_point[] = {"8000000", "8000000", "1", "7"};
      cmd_scan(4, one_point);
      char file[4096];
      size_t len = build_snp_text(file, sizeof(file), 51, "\n", true, false, false);
      sd_load_bytes(file, len);
      g_media_limit = 256; // first rows have overwritten the paused capture
    }
    g_sweep_sample_calls = 0;
    g_stall_after_samples = cal_file ? 7 : 0; // CH1 mid-grid, or the first wait
    g_deliver_dma = true;
    config._bandwidth = cal_file ? 0 : 511; // all 513 frames must fit when DMA returns
    systime_t start = host_systime = UINT32_MAX - MS2ST(1);
    int writes = g_flash_writes;
    open_import(cal_file ? FMT_CAL_FILE : FMT_S1P_FILE, cal_file ? "NEW.CAL" : "BAD.S1P");
    systime_t elapsed = host_systime - start;
    CHECK(elapsed >= MS2ST(20) && elapsed < MS2ST(200));
    if (!cal_file) CHECK(elapsed >= DELAY_SWEEP_START + 513 * DSP_BUFFER_TICKS + MS2ST(20));
    CHECK(g_stall_wakes > 0 && g_sweep_sample_calls == g_stall_after_samples);
    CHECK(sweep_capture_unavailable() && p_sweep == 0 && wait_count == 0);
    if (partial_cal) {
      CHECK(getFrequency(0) == 50000 && sweep_points == POINTS_COUNT_DEFAULT && lastsaveid == NO_SAVE_SLOT);
      CHECK(strstr(g_lcd_log, "uncalibrated"));
    } else {
      CHECK(getFrequency(0) == (cal_file ? 4000000u : 8000000u));
      CHECK(sweep_points == (cal_file ? 45 : 1));
    }
    CHECK(!!(sweep_mode & SWEEP_ENABLE) == cal_file);
    CHECK(strstr(g_lcd_log, TRACE_UNAVAILABLE) && !strstr(g_lcd_log, "remeasured"));

    // No DMA while unavailable. Run the normal loop for each queued command.
    // It must still process input and return no sample bytes, including scan_bin.
    unsigned waits = g_stall_wakes;
    char queries[][48] = {"data 0", "data 1", "scan 1000000 3000000 21 7", "scan_bin 1000000 3000000 21 7", "dump"};
    reset_lcd_capture();
    request_to_redraw(REDRAW_PLOT | REDRAW_AREA);
    trace_index[0][0].x = 123;
    for (unsigned i = 0; i < ARRAY_COUNT(queries); i++) {
      operation_requested = OP_CONSOLE;
      run_queued_command(queries[i]);
      CHECK(strcmp(g_shell_out, TRACE_UNAVAILABLE VNA_SHELL_NEWLINE_STR) == 0);
      CHECK(operation_requested == OP_NONE && g_stall_wakes == waits);
    }
    CHECK(strstr(g_lcd_log, TRACE_UNAVAILABLE) && trace_index[0][0].x == 123);
    char cal_query[] = "data 2"; // coherent calibration properties remain readable
    run_queued_command(cal_query);
    CHECK(g_shell_out_len > 0 && !strstr(g_shell_out, TRACE_UNAVAILABLE));
    unsigned char existing[] = "previous export";
    sd_load_bytes(existing, sizeof(existing));
    for (int format = FMT_S1P_FILE; format <= FMT_S2P_FILE; format++) {
      reset_lcd_capture();
      ui_save_file("existing", format);
      CHECK(strcmp(g_msgbox_txt, TRACE_UNAVAILABLE) == 0);
      CHECK(g_mounts == 0 && g_sd_write_calls == 0 && g_flash_writes == writes);
      CHECK(g_sd_size == sizeof(existing) && !memcmp(g_sd_buf, existing, sizeof(existing)));
    }
    i2s_lld_serve_rx_interrupt(0); // No half/full transfer: still unavailable.
    thread1_loop_step();
    CHECK(g_stall_wakes == waits);
    // A single callback followed by another stall gives one bounded retry.
    i2s_lld_serve_rx_interrupt(STM32_DMA_ISR_HTIF);
    thread1_loop_step();
    CHECK(sweep_capture_unavailable() && g_stall_wakes > waits && !measurement_io_active);
    // Full DMA resumes. The paused one-point scan stays frozen in frequency
    // domain, while the running CAL recovers its time-domain display.
    g_stall_after_samples = -1;
    // This fixture exercises the trace, independently of target-size marker bitmaps.
    for (int m = 0; m < MARKERS_MAX; m++) markers[m].enabled = false;
    g_sweep_sample_calls = 0;
    g_mock_s11[0] = 0.625f;
    g_mock_s21[1] = -0.5f;
    i2s_lld_serve_rx_interrupt(STM32_DMA_ISR_HTIF);
    thread1_loop_step();
    CHECK(!sweep_capture_unavailable() && !measurement_io_active);
    CHECK(g_sweep_sample_calls == 2 * sweep_points && p_sweep == sweep_points);
    CHECK(!!(sweep_mode & SWEEP_ENABLE) == cal_file && g_flash_writes == writes);
    if (cal_file) {
      CHECK(g_fft_calls == 2 && measured[0][0][0] == 9.0f);
      CHECK(!(capture_flags & CAPTURE_PENDING_DISPLAY));
    } else {
      CHECK(g_fft_calls == 0 && sweep_capture_is_frozen() && getFrequency(0) == 8000000u);
      ui_save_file("restored", FMT_S2P_FILE);
      g_sd_buf[g_sd_size] = '\0';
      CHECK(strstr((char *)g_sd_buf, "8000000  0.625000000"));
      CHECK(g_sweep_sample_calls == 2);
    }
  }
}

static void test_import_while_dma_remains_stopped(void) {
  for (int resume = 0; resume <= 1; resume++) {
    reset_host_state();
    for (int m = 0; m < MARKERS_MAX; m++) markers[m].enabled = false;
    g_inject_sample = true;
    g_stall_after_samples = 0;
    properties_t cal = current_props;
    cal.magic = PROPERTIES_MAGIC;
    cal.checksum = properties_checksum(&cal);
    sd_load_bytes(&cal, sizeof(cal));
    open_import(FMT_CAL_FILE, "TEST.CAL");
    CHECK(sweep_capture_unavailable());
    char file[4096];
    size_t len = build_snp_text(file, sizeof(file), 21, "\n", true, true, false);
    sd_load_bytes(file, len);
    open_import(FMT_S2P_FILE, "TEST.S2P");
    CHECK(!sweep_capture_unavailable() && sweep_capture_is_frozen() && g_sweep_sample_calls == 0);
    unsigned wakes = g_stall_wakes;
    float held[2][SWEEP_POINTS_MAX][2];
    memcpy(held, measured, sizeof(held));
    char data[] = "data 0";
    run_queued_command(data);
    float re, im;
    CHECK(sscanf(g_shell_out, "%f %f", &re, &im) == 2);
    CHECK(fabsf(re - .1f) < 1e-6f && fabsf(im + .2f) < 1e-6f);
    reset_sd_mock();
    ui_save_file("held", FMT_S2P_FILE);
    CHECK(g_sd_write_calls > 0 && g_stall_wakes == wakes);
    char gated[][48] = {"scan 1000000 21000000 21 7", "scan_bin 1000000 21000000 21 7",
                         "dump", "cal load", "cal open", "cal short", "cal thru", "cal isoln"};
    uint16_t prior_status = cal_status;
    for (size_t i = 0; i < ARRAY_COUNT(gated); i++) {
      run_queued_command(gated[i]);
      CHECK(strcmp(g_shell_out, ACQUISITION_UNAVAILABLE VNA_SHELL_NEWLINE_STR) == 0);
    }
    selection = 0;
    reset_lcd_capture();
    menu_calop_acb(CAL_OPEN, NULL);
    CHECK(selection == 0 && strstr(g_lcd_log, ACQUISITION_UNAVAILABLE));
    CHECK(cal_status == prior_status && g_stall_wakes == wakes);
    char status[] = "cal";
    run_queued_command(status);
    CHECK(!strstr(g_shell_out, "unavailable") && g_shell_out_len > 0);

    if (resume) {
      char command[] = "resume";
      VNAShell_executeLine(command);
      if (shell_function) thread1_loop_step();
      thread1_loop_step();
      CHECK(sweep_mode & SWEEP_ENABLE);
      CHECK(g_stall_wakes == wakes && sweep_capture_unavailable());
    }
    // A real half-transfer alone cannot clear the fault. The entire bounded
    // accumulation must succeed, and a verification probe preserves the file.
    i2s_lld_serve_rx_interrupt(STM32_DMA_ISR_HTIF);
    thread1_loop_step();
    CHECK(g_stall_wakes > wakes && recovery_grid != RECOVERY_IDLE);
    CHECK(memcmp(measured, held, sizeof(held)) == 0);
    g_stall_after_samples = -1;
    g_deliver_dma = true;
    i2s_lld_serve_rx_interrupt(STM32_DMA_ISR_TCIF);
    thread1_loop_step();
    CHECK(recovery_grid == RECOVERY_IDLE && !measurement_io_active);
    if (!resume) {
      CHECK(sweep_capture_is_frozen() && memcmp(measured, held, sizeof(held)) == 0);
      CHECK(!(sweep_mode & SWEEP_ENABLE));
    } else {
      CHECK(g_sweep_sample_calls == 2 * sweep_points && p_sweep == sweep_points);
    }
  }
}

static void test_cal_media_error_recovery(void) {
  reset_host_state();
  properties_t file = current_props;
  file.magic = PROPERTIES_MAGIC;
  file._frequency0 = 5000000u;
  file._sweep_points = 51;
  file.checksum = properties_checksum(&file);
  const int failures[] = {0, 512, sizeof(file) - 1};
  for (size_t i = 0; i < ARRAY_COUNT(failures); i++) {
    reset_host_state();
    frequency0 = 3000000u;
    if (i == 1) CHECK(caldata_save(1) == 0);
    frequency0 = 1111111u; // unsaved live change
    update_frequencies();
    props_mode |= DOMAIN_TIME;
    if (i != 1) sweep_mode |= SWEEP_ENABLE; // leave the slot-recall case paused
    sd_load_bytes(&file, sizeof(file));
    g_media_limit = failures[i];
    g_inject_sample = true;
    g_fault_eof = i == 2;
    int writes = g_flash_writes;
    open_import(FMT_CAL_FILE, "TEST.CAL");
    CHECK(strstr(g_lcd_log, "Read err") && g_flash_writes == writes && g_sd_write_calls == 0);
    CHECK((props_mode & DOMAIN_TIME) && !!(sweep_mode & SWEEP_ENABLE) == (i != 1));
    if (i == 0) {
      CHECK(frequency0 == 1111111u && g_sweep_sample_calls == 0);
    } else {
      CHECK(g_sweep_sample_calls == 2 * sweep_points && p_sweep == sweep_points && g_fft_calls == 2);
      if (i == 1) {
        CHECK(strstr(g_lcd_log, "slot restored") && lastsaveid == 1);
        CHECK(getFrequency(0) == 3000000u && sweep_points == 21);
      } else {
        CHECK(strstr(g_lcd_log, "uncalibrated") && lastsaveid == NO_SAVE_SLOT);
        CHECK(getFrequency(0) == 50000u && !(cal_status & CALSTAT_APPLY));
      }
    }
    CHECK(getFrequency(0) == frequency0);
    // Load another grid after recovery. Legacy CRC warnings still represent a
    // committed CAL, including when the read-only file subsequently fails to close.
    properties_t next = file;
    if (i == 2) next._mode |= DOMAIN_TIME;
    next.checksum = properties_checksum(&next);
    if (i == 1) next.checksum ^= 1;
    sd_load_bytes(&next, sizeof(next));
    if (i != 0) g_sd_close_res = FR_DISK_ERR;
    reset_lcd_capture();
    g_mock_s11[0] = -.375f; g_mock_s21[1] = .625f;
    int prev_samples = g_sweep_sample_calls;
    int prev_fft = g_fft_calls;
    open_import(FMT_CAL_FILE, "TEST.CAL");
    CHECK(getFrequency(0) == 5000000u && getFrequency(50) == next._frequency1 && sweep_points == 51);
    CHECK(p_sweep == 51 && g_sweep_sample_calls == prev_samples + 102);
    CHECK(!!(sweep_mode & SWEEP_ENABLE) == (i != 1));
    CHECK(!!(props_mode & DOMAIN_TIME) == (i == 2));
    CHECK(g_flash_writes == writes && g_sd_write_calls == 0);
    CHECK(g_mounts == 1 && g_unmounts == (i != 0));
    if (i != 0) CHECK(strstr(g_lcd_log, "SD close failed"));
    if (i == 1) CHECK(strstr(g_lcd_log, "Bad CRC! Loaded"));
    if (i == 2) {
      CHECK(strstr(g_lcd_log, "File loaded") && g_fft_calls == prev_fft + 2);
      CHECK(measured[0][0][0] == 9.0f);
    } else {
      CHECK(g_fft_calls == prev_fft);
      for (unsigned j = 0; j < sweep_points; j++)
        CHECK(fabsf(measured[0][j][0] + .375f) < 1e-6f && fabsf(measured[1][j][1] - .625f) < 1e-6f);
    }
    g_sd_close_res = FR_OK;
    open_import(FMT_CAL_FILE, "TEST.CAL");
    CHECK(g_mounts == 2 && g_unmounts == (i != 0));
  }
}

static void test_touchstone_ri_fields(void) {
  char file[2048];
  FILINFO fno = {0};
  const char *valid = "+.125 -2.e-1 12345678901234567890e-19 -1E+2";
  size_t len = 0;
  for (int i = 0; i < 21; i++)
    len += (size_t)snprintf(file + len, sizeof(file) - len, "%u %s\n",
                            1000000u + (unsigned)i * 1000000u, valid);
  reset_host_state();
  sd_load_bytes(file, len);
  fno.fsize = len;
  CHECK(load_snp(fs_file, &fno, FMT_S2P_FILE) == NULL);
  CHECK(fabsf(measured[0][20][0] - 0.125f) < 1e-6f);
  CHECK(fabsf(measured[0][20][1] + 0.2f) < 1e-6f);
  CHECK(fabsf(measured[1][20][0] - 1.2345679f) < 1e-6f);
  CHECK(measured[1][20][1] == -100.0f);

  float value;
  char near_limit[] = "340282356779733661637539395458142568447";
  char underflow[] = "-1e-99999999999999";
  CHECK(snp_parse_ri(near_limit, &value) && value == FLT_MAX);
  CHECK(snp_parse_ri(underflow, &value) && value == 0.0f);

  const char *bad_rows[] = {
    "1junk 0", "1e 0", "0 -2e+", "0 .", "+ 0", "0 1.2.3", "1k 0", "0 -Inf",
    "NaN 0", "4e38 0", "0 -1e99999999999999999999999", "3.4028236e38 0",
    "340282356779733661637539395458142568448 0", "\"1\" 0",
    "1 2 3 4junk", "1 2 3 4 0 0 0 1e-",
  };
  for (size_t test = 0; test < ARRAY_COUNT(bad_rows); test++) {
    bool s2p = test >= ARRAY_COUNT(bad_rows) - 2;
    len = 0;
    for (int i = 0; i < 21; i++)
      len += (size_t)snprintf(file + len, sizeof(file) - len, "%u %s\n",
                              2000000u + (unsigned)i * 1000000u,
                              i == 20 ? bad_rows[test] : (s2p ? "2 3 4 5" : "2 3"));
    sd_load_bytes(file, len);
    fno.fsize = len;
    const char *error = load_snp(fs_file, &fno, s2p ? FMT_S2P_FILE : FMT_S1P_FILE);
    CHECK(error && !strcmp(error, "Format err"));
    CHECK(sweep_capture_is_frozen() && sweep_points == 21 && frequency0 == 1000000u);
    CHECK(fabsf(measured[0][0][0] - 0.125f) < 1e-6f && measured[1][20][1] == -100.0f);
  }

  // An embedded NUL in the last RI token must not concatenate its two digits.
  len = 0;
  for (unsigned i = 0; i < 20; i++)
    len += (size_t)snprintf(file + len, sizeof(file) - len, "%u 2 3\n", 2000000u + i * 1000000u);
  static const char corrupt_row[] = "22000000 1\0" "2 3\n";
  memcpy(file + len, corrupt_row, sizeof(corrupt_row) - 1);
  len += sizeof(corrupt_row) - 1;
  sd_load_bytes(file, len);
  fno.fsize = len;
  const char *error = load_snp(fs_file, &fno, FMT_S1P_FILE);
  CHECK(error && !strcmp(error, "Format err"));
  CHECK(sweep_capture_is_frozen() && sweep_points == 21 && frequency0 == 1000000u);
  CHECK(fabsf(measured[0][0][0] - 0.125f) < 1e-6f && measured[1][20][1] == -100.0f);
}

static void test_syn27_line_readers_and_snp_validation(void) {
  FILINFO fno;
  memset(&fno, 0, sizeof(fno));
  char snp[8192];

  // 1) All 3 line endings (\r, \n, \r\n) + empty lines + no trailing EOL in load_snp (S1P & S2P)
  const char *eols[] = { "\r", "\n", "\r\n" };
  for (size_t e = 0; e < ARRAY_COUNT(eols); e++) {
    for (int s2p = 0; s2p <= 1; s2p++) {
      for (int tail = 0; tail <= 1; tail++) {
        reset_host_state();
        size_t len = build_snp_text(snp, sizeof(snp), 21, eols[e], tail != 0, s2p != 0, false);
        sd_load_bytes(snp, len);
        fno.fsize = len;
        CHECK(load_snp(fs_file, &fno, s2p ? FMT_S2P_FILE : FMT_S1P_FILE) == NULL);
        CHECK(sweep_points == 21u);
        CHECK(frequency0 == 1000000u && frequency1 == 21000000u);
        CHECK(fabsf(measured[0][20][0] - 0.1f) < 1e-5f);
        if (s2p)
          CHECK(fabsf(measured[1][20][0] - 0.3f) < 1e-5f);
      }
    }
  }

  // 2) Non-linear grid, missing fields, malformed tokens reject WITHOUT mutating current_props or measured[]
  reset_host_state();
  sweep_points = 45u; frequency0 = 2000000u; frequency1 = 90000000u;
  measured[0][0][0] = 77.0f; measured[0][0][1] = -77.0f;
  measured[0][19][0] = 88.0f;
  size_t nl_len = build_snp_text(snp, sizeof(snp), 21, "\n", true, false, true);
  sd_load_bytes(snp, nl_len);
  fno.fsize = nl_len;
  CHECK(load_snp(fs_file, &fno, FMT_S1P_FILE) != NULL);
  CHECK(sweep_points == 45u && frequency0 == 2000000u && frequency1 == 90000000u);
  CHECK(fabsf(measured[0][0][0] - 77.0f) < 1e-6f && fabsf(measured[0][19][0] - 88.0f) < 1e-6f);

  // 20 valid lines followed by a short 2-field 21st line (closes n21 and proves 2-pass leaves measured[] intact)
  size_t pos20 = (size_t)snprintf(snp, sizeof(snp), "# Hz S RI R 50\n");
  for (int i = 0; i < 20; i++)
    pos20 += (size_t)snprintf(snp + pos20, sizeof(snp) - pos20, "%u 0.1 -0.2\n", 1000000u + (uint32_t)i * 1000000u);
  pos20 += (size_t)snprintf(snp + pos20, sizeof(snp) - pos20, "21000000 0.5\n");
  sd_load_bytes(snp, pos20);
  fno.fsize = pos20;
  CHECK(load_snp(fs_file, &fno, FMT_S1P_FILE) != NULL);
  CHECK(sweep_points == 45u);
  CHECK(fabsf(measured[0][0][0] - 77.0f) < 1e-6f && fabsf(measured[0][19][0] - 88.0f) < 1e-6f);

  // Decimal frequency strings ("1000000.0") and long (>127 char) comment lines are accepted
  reset_host_state();
  size_t dpos = (size_t)snprintf(snp, sizeof(snp), "# Hz S RI R 50\n! ");
  for (int k = 0; k < 150; k++) snp[dpos++] = 'C';
  dpos += (size_t)snprintf(snp + dpos, sizeof(snp) - dpos, "\n");
  for (int i = 0; i < 21; i++)
    dpos += (size_t)snprintf(snp + dpos, sizeof(snp) - dpos, "%u.0 0.25 -0.5\n", 1000000u + (uint32_t)i * 1000000u);
  sd_load_bytes(snp, dpos);
  fno.fsize = dpos;
  CHECK(load_snp(fs_file, &fno, FMT_S1P_FILE) == NULL);
  CHECK(sweep_points == 21u && frequency0 == 1000000u && frequency1 == 21000000u);
  CHECK(fabsf(measured[0][0][0] - 0.25f) < 1e-5f);

  const char *bad_s1p = "# Hz S RI R 50\n1000000 0.5\n";
  sd_load_bytes(bad_s1p, strlen(bad_s1p));
  CHECK(load_snp(fs_file, &fno, FMT_S1P_FILE) != NULL);

  const char *bad_s2p = "# Hz S RI R 50\n1000000 0.1 0.2 0.3\n";
  sd_load_bytes(bad_s2p, strlen(bad_s2p));
  CHECK(load_snp(fs_file, &fno, FMT_S2P_FILE) != NULL);

  const char *bad_freq = "# Hz S RI R 50\nnotanumber 0.1 0.2\n";
  sd_load_bytes(bad_freq, strlen(bad_freq));
  CHECK(load_snp(fs_file, &fno, FMT_S1P_FILE) != NULL);

  // 3) load_cmd accepts \n, \r\n, empty lines, and final line without EOL
  reset_host_state();
  const char *cmd_script = "\r\n\nsweep 10000000 50000000\n\npower 1";
  sd_load_bytes(cmd_script, strlen(cmd_script));
  CHECK(load_cmd(fs_file, &fno, FMT_CMD_FILE) == NULL);
  CHECK(frequency0 == 10000000u && frequency1 == 50000000u);
  CHECK(current_props._power == 1u);

  // 4) sd_card_load_config accepts \n, \r\n, empty lines, and final line without EOL
  reset_host_state();
  const char *cfg_ini = "sweep 20000000 80000000\n\npower 2";
  sd_load_bytes(cfg_ini, strlen(cfg_ini));
  CHECK(sd_card_load_config() == TRUE);
  CHECK(frequency0 == 20000000u && frequency1 == 80000000u);
  CHECK(current_props._power == 2u);
}

static void test_syn43_no_format_string_injection(void) {
  reset_host_state();
  ui_message_box("%n%s%x", "%n%p%x", 1);
  CHECK(g_lcd_printf_calls >= 2);
  CHECK(g_lcd_unsafe_fmt == 0);
  CHECK(strcmp(g_msgbox_hdr, "%n%s%x") == 0);
  CHECK(strcmp(g_msgbox_txt, "%n%p%x") == 0);

  reset_lcd_capture();
  browser_draw_button(0, "%n%s%x");
  CHECK(g_lcd_printf_calls == 1);
  CHECK(g_lcd_unsafe_fmt == 0);
  CHECK(strcmp(g_last_lcd_text, "%n%s%x") == 0);

  // load_bmp and load_tiff render fno->fname via "%s", never raw fname as format
  reset_host_state();
  uint8_t bmp_img[sizeof(bmp_header_v4) + LCD_WIDTH * LCD_HEIGHT * 2];
  memcpy(bmp_img, bmp_header_v4, sizeof(bmp_header_v4));
  sd_load_bytes(bmp_img, sizeof(bmp_img));
  FILINFO fno = { .fsize = sizeof(bmp_img) };
  snprintf(fno.fname, sizeof(fno.fname), "%%n%%s.bmp");
  CHECK(load_bmp(fs_file, &fno, FMT_BMP_FILE) == NULL);
  CHECK(g_lcd_unsafe_fmt == 0);
  CHECK(strcmp(g_last_lcd_text, "%n%s.bmp") == 0);

  // load_bmp short read rejects instead of returning NULL
  sd_load_bytes(bmp_img, sizeof(bmp_img));
  g_sd_short_read_on_call = 5;
  CHECK(load_bmp(fs_file, &fno, FMT_BMP_FILE) != NULL);

  // load_tiff safe "%s" fname and short-read rejection
  reset_host_state();
  CHECK(save_tiff(fs_file, FMT_TIF_FILE) == FR_OK);
  uint8_t tif_img[sizeof(g_sd_buf)];
  size_t tif_len = g_sd_size;
  memcpy(tif_img, g_sd_buf, tif_len);
  sd_load_bytes(tif_img, tif_len);
  snprintf(fno.fname, sizeof(fno.fname), "%%n%%s.tif");
  fno.fsize = (FSIZE_t)tif_len;
  CHECK(load_tiff(fs_file, &fno, FMT_TIF_FILE) == NULL);
  CHECK(g_lcd_unsafe_fmt == 0);
  CHECK(strcmp(g_last_lcd_text, "%n%s.tif") == 0);

  sd_load_bytes(tif_img, tif_len);
  g_sd_short_read_on_call = 5;
  CHECK(load_tiff(fs_file, &fno, FMT_TIF_FILE) != NULL);

  // menu_draw_buttons renders "66%" (single %), never "66%%" (regression test for SYN-43)
  reset_host_state();
  velocity_factor = 66u;
  menu_draw_buttons(menu_transform, 0xFFFFFFFFu);
  CHECK(g_lcd_unsafe_fmt == 0);
  CHECK(strstr(g_lcd_log, "66%") != NULL);
  CHECK(strstr(g_lcd_log, "66%%") == NULL);
}

static void check_sd_read_frame(unsigned bytes, int fail_at, bool short_read, bool close_error) {
  char *args[] = {"data.bin", "checked"};
  for (int checked = 0; checked <= 1; checked++) {
    reset_host_state();
    g_sd_size = bytes;
    g_browser_fixture = args[0]; // Track the lifetime of the file handle.
    for (unsigned i = 0; i < bytes; i++) g_sd_buf[i] = (uint8_t)i;
    if (bytes >= 17) memcpy(g_sd_buf, "ch> err: read\r\n\xff\xff", 17);
    if (short_read) g_sd_short_read_on_call = fail_at;
    else g_sd_error_read_on_call = fail_at;
    if (close_error) g_sd_close_res = FR_DISK_ERR;

    cmd_sd_read(checked ? 2 : 1, args);
    shell_printf(VNA_SHELL_PROMPT_STR);
    CHECK(!g_import_file_open);
    CHECK(g_unmounts == (int)close_error);

    const uint8_t *wire = (const uint8_t *)g_shell_out;
    const unsigned good = fail_at < 0 ? bytes : (unsigned)fail_at * 512;
    const bool failed = fail_at >= 0 || close_error;
    unsigned pos = 0;
    if (checked) {
      for (unsigned read = 0; read < good;) {
        CHECK(pos + 2 <= g_shell_out_len);
        unsigned len = wire[pos] | ((unsigned)wire[pos + 1] << 8);
        pos += 2;
        CHECK(len && len <= 512 && len <= good - read && pos + len <= g_shell_out_len);
        CHECK(!memcmp(wire + pos, g_sd_buf + read, len));
        pos += len;
        read += len;
      }
      CHECK(pos + 2 <= g_shell_out_len);
      CHECK(wire[pos] == (failed ? 255 : 0) && wire[pos + 1] == wire[pos]);
      pos += 2;
    } else {
      CHECK(g_shell_out_len >= 4 + bytes);
      const uint8_t header[4] = {bytes & 255, bytes >> 8, 0, 0};
      CHECK(!memcmp(wire, header, sizeof(header)));
      CHECK(!memcmp(wire + 4, g_sd_buf, good));
      for (unsigned i = good; i < bytes; i++) CHECK(wire[4 + i] == 0);
      pos = 4 + bytes;
      if (failed) {
        static const char failure[] = "err: read\r\n";
        CHECK(!memcmp(wire + pos, failure, sizeof(failure) - 1));
        pos += sizeof(failure) - 1;
      }
    }
    CHECK(pos + 4 == g_shell_out_len && !memcmp(wire + pos, "ch> ", 4));
  }
}

static void test_sd_read_frames(void) {
  check_sd_read_frame(0, -1, false, false);
  check_sd_read_frame(1024, -1, false, false);
  check_sd_read_frame(536, -1, false, false);
  check_sd_read_frame(536, 0, false, false);
  check_sd_read_frame(536, 1, false, false);
  check_sd_read_frame(536, 1, true, false);
  check_sd_read_frame(536, -1, false, true);
  check_sd_read_frame(0, -1, false, true);

  char *args[] = {"data.bin", "checked"};
  for (int checked = 0; checked <= 1; checked++) {
    reset_host_state();
    g_sd_size = 65536;
    g_browser_fixture = args[0];
    g_write_limit = 24; // Transport disconnects in the first block.
    cmd_sd_read(checked ? 2 : 1, args);
    CHECK(!g_import_file_open && g_shell_out_len == g_write_limit);
    CHECK(g_sd_read_calls == 1 && g_write_calls == 2);
  }
  reset_host_state();
  g_sd_size = 65536;
  g_browser_fixture = args[0];
  g_sd_error_read_on_call = 0;
  g_write_limit = 24; // Disconnect during legacy padding after a failed read.
  cmd_sd_read(1, args);
  CHECK(!g_import_file_open && g_write_calls == 2 && g_shell_out_len == 24);
#if FF_FS_EXFAT
  reset_host_state();
  g_sd_size = UINT64_C(1) << 32;
  g_browser_fixture = args[0];
  cmd_sd_read(1, args);
  CHECK(!strcmp(g_shell_out, "err: size\r\n") && !g_import_file_open);
  reset_shell();
  g_sd_error_read_on_call = 0;
  cmd_sd_read(2, args);
  CHECK(g_shell_out_len == 2 && !memcmp(g_shell_out, "\xff\xff", 2) && !g_import_file_open);
#endif
}

static void test_i2c_measurement_fault(void) {
  reset_host_state();
  g_inject_sample = true;
  g_nack_channel = 1;
  char *scan_args[] = {"1000000", "21000000", "21", "7"};
  cmd_scan_bin(4, scan_args);
  CHECK(strcmp(g_shell_out, "err: i2c" VNA_SHELL_NEWLINE_STR) == 0);
  CHECK(rf_i2c_failed && recovery_grid == RECOVERY_FROZEN_GRID);
  CHECK(g_sweep_sample_calls == 1 && p_sweep == 0);
  CHECK(prepare_touchstone_export(SWEEP_CH0_MEASURE) == TOUCHSTONE_UNAVAILABLE);
  reset_shell();
  cmd_data(0, NULL);
  CHECK(strcmp(g_shell_out, TRACE_UNAVAILABLE VNA_SHELL_NEWLINE_STR) == 0);

  // Retry initialization without DMA, then wait for a real sample interrupt.
  g_nack_channel = -1;
  thread1_loop_step();
  CHECK(!rf_i2c_failed && sweep_capture_unavailable());
  for (unsigned m = 0; m < MARKERS_MAX; ++m) markers[m].enabled = false;
  i2s_lld_serve_rx_interrupt(STM32_DMA_ISR_HTIF);
  thread1_loop_step();
  CHECK(sweep_capture_is_frozen() && !sweep_capture_unavailable());
  CHECK(p_sweep == sweep_points && g_sweep_sample_calls == 1 + 2 * sweep_points);

  // A failed collection cannot change the prior calibration, even when the
  // requested grid differs and collection would normally reset its flags.
  g_nack_channel = 0;
  cal_frequency0 = 1234567;
  cal_status = CALSTAT_LOAD;
  cal_data[CAL_OPEN][0][0] = 0.875f;
  uint16_t saved_bandwidth = config._bandwidth;
  CHECK(!cal_collect(CAL_OPEN));
  CHECK(rf_i2c_failed && sweep_capture_unavailable());
  CHECK(cal_frequency0 == 1234567 && cal_status == (CALSTAT_LOAD | CALSTAT_INTERPOLATED));
  CHECK(cal_data[CAL_OPEN][0][0] == 0.875f && config._bandwidth == saved_bandwidth);
  g_nack_channel = -1;
  rf_i2c_failed = false;
  recovery_grid = RECOVERY_IDLE;
}

static void test_paused_export_during_i2c_recovery(void) {
  reset_host_state();
  trace[0].enabled = true;
  trace[0].channel = 0;
  capture_flags = SWEEP_CH0_MEASURE; // only the reflection channel is coherent
  recovery_grid = RECOVERY_IDLE;
  rf_i2c_failed = true;
  g_stall_after_samples = 0; // codec clock has not started
  for (unsigned m = 0; m < MARKERS_MAX; ++m) markers[m].enabled = false;
  thread1_loop_step();
  CHECK(recovery_grid == RECOVERY_VERIFY_DMA && !rf_i2c_failed);
  CHECK(prepare_touchstone_export(SWEEP_CH0_MEASURE) == TOUCHSTONE_READY);
  const unsigned char existing[] = "existing measurement";
  sd_load_bytes(existing, sizeof(existing));
  ui_save_file("existing", FMT_S2P_FILE); // needs an unmeasured channel
  CHECK(strcmp(g_msgbox_txt, TRACE_UNAVAILABLE) == 0);
  props_mode |= DOMAIN_TIME;
  ui_save_file("existing", FMT_S1P_FILE); // needs a fresh frequency-domain sweep
  CHECK(strcmp(g_msgbox_txt, TRACE_UNAVAILABLE) == 0);
  CHECK(!g_mounts && !g_sd_write_calls && !g_stall_wakes);
  CHECK(g_sd_size == sizeof(existing) && !memcmp(g_sd_buf, existing, sizeof(existing)));
  recovery_grid = RECOVERY_IDLE;
}
int main(void) {
  test_i2c_measurement_fault();
  test_sd_read_frames();
  test_paused_export_during_i2c_recovery();
  test_syn22_data_and_snp_domain_time();
  test_scan_capture_channels();
  test_host_grid_td_export();
  test_export_restores_td_on_io_error();
  test_syn25_sd_write_and_close_errors();
  test_syn29_digit_separator_isolation();
  test_syn26_cal_checksum_and_load_cal();
  test_busy_import_and_first_read_error();
  test_snp_media_error_recovery();
  test_frozen_grid_after_partial_snp();
  test_cal_media_error_recovery();
  test_stalled_import_acquisition();
  test_import_while_dma_remains_stopped();
  test_touchstone_units();
  test_touchstone_ri_fields();
  test_syn27_line_readers_and_snp_validation();
  test_syn43_no_format_string_injection();
  printf("test_wi7_save_export_import: all checks passed\n");
  return 0;
}
