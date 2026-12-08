#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define HOST_CUSTOM_THREAD_HOOKS
#define HOST_CUSTOM_OSAL_HOOKS
#define HOST_CUSTOM_HAL_HOOKS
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
struct ch_thread {
  int id;
};
static thread_t host_thread_ui = {1};
static thread_t host_thread_shell = {2};
static thread_t *g_current_thread = &host_thread_shell;
thread_t *chThdGetSelfX(void) { return g_current_thread; }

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
SerialUSBConfig serusbcfg = {&USBD1};
USBDriver USBD1 = {0};
SerialUSBDriver SDU1 = {0, &serusbcfg, 0, 0};
SerialUSBDriver SD1 = {0, &serusbcfg, 0, 0};

pixel_t spi_buffer[SPI_BUFFER_SIZE];
uint8_t touch_cal_status = 0;
uint8_t redraw_request = 0;
int16_t adc_vbat_value = 4000;
const uint8_t x5x7_bits[256 * 8] = {0};
const uint8_t x6x10_bits[256 * 10] = {0};
const uint8_t numfont16x22[20 * 11] = {0};

static int g_sys_lock_depth = 0;
static int g_enqueue_calls = 0;
static bool g_touch_in_timed_dialog;
static char *g_idle_command;
static unsigned g_wfi_calls;
static void (*g_while_parked)(void);
static msg_t g_wake_result;
static bool g_touch_during_transfer;
static unsigned g_transfer_bytes, g_draw_calls;
static bool g_file_open;
static bool g_preempt_shell_on_sleep = false;
static bool g_preempt_seen_nonnull_stream = false;
static int g_preempt_shell_calls = 0;
static char g_shell_out[8192];
static size_t g_shell_out_len = 0;
static int g_stream_write_calls = 0;
static int g_stream_read_calls = 0;
static uint8_t g_sd_busy_at_mount = 0, g_sd_busy_at_open = 0, g_sd_busy_at_read = 0, g_sd_busy_at_write = 0, g_sd_busy_at_close = 0;
static uint8_t g_sd_busy_at_opendir = 0, g_sd_busy_at_closedir = 0, g_lcd_busy_at_msg = 0, g_sweep_busy_at_sample = 0;
static bool g_trigger_sweep_mode_capture = false;
static FRESULT g_mount_res = FR_OK, g_open_res = FR_OK, g_opendir_res = FR_OK;
static const char *g_sd_text = "";
static size_t g_sd_pos = 0;
static size_t g_dir_pos = 0;
static int g_hw_touch_stat = 0;
static int g_touch_poll_count = 0;
static int g_release_on_poll = -1;
static int g_msg0_wait_stage = 0;
static int g_msg0_dismiss_calls = 0;

void osalSysLock(void) { g_sys_lock_depth++; }
void osalSysUnlock(void) { CHECK(g_sys_lock_depth > 0); g_sys_lock_depth--; }
void osalThreadDequeueNextI(threads_queue_t *tqp, msg_t msg) {
  (void)tqp;
  CHECK(g_sys_lock_depth == 1);
  g_wake_result = msg;
}
msg_t osalThreadEnqueueTimeoutS(threads_queue_t *tqp, systime_t time) {
  (void)tqp; (void)time;
  CHECK(g_sys_lock_depth == 1);
  g_enqueue_calls++;
  if (!g_while_parked) return MSG_OK;
  g_wake_result = 99;
  osalSysUnlock();
  g_current_thread = &host_thread_ui;
  g_while_parked();
  g_current_thread = &host_thread_shell;
  osalSysLock();
  CHECK(g_wake_result != 99);
  return g_wake_result;
}
void osalOsRescheduleS(void) {}
int usbGetDriverStateI(void *usbp) { (void)usbp; return USB_ACTIVE; }
void sduDisconnectI(SerialUSBDriver *sdup) { (void)sdup; }
void sduConfigureHookI(SerialUSBDriver *sdup) { (void)sdup; }
void qResetI(void *q) { (void)q; }
void host_wfi_hook(void) {
  g_wfi_calls++;
  g_sweep_busy_at_sample = sweep_mode & SWEEP_UI_BUSY;
  wait_count = 0;
}

void chThdSleepMilliseconds(uint32_t ms) {
  host_systime += MS2ST(ms);
  if (g_touch_in_timed_dialog && ms == 2000) {
    g_touch_in_timed_dialog = false;
    remote_touch_set(REMOTE_PRESS, 10, 10);
    remote_touch_set(REMOTE_RELEASE, 10, 10);
    char cfg[] = "config";
    VNAShell_executeLine(cfg);
    CHECK(g_enqueue_calls == 1 && !strstr(g_shell_out, "err: busy"));
  }
  if (g_preempt_shell_on_sleep && g_current_thread == &host_thread_ui) {
    g_preempt_shell_on_sleep = false;
    g_preempt_shell_calls++;
    // Simulate USB shell thread waking up mid-script while Thread1 sleeps in cmd_msg
    g_current_thread = &host_thread_shell;
    g_preempt_seen_nonnull_stream = (shell_stream == (BaseSequentialStream *)&SDU1);
    uint8_t dummy = 0;
    shell_write("e", 1);
    shell_read(&dummy, 1);
    char usb_cmd[32];
    strcpy(usb_cmd, "version");
    VNAShell_executeLine(usb_cmd);
    g_current_thread = &host_thread_ui;
  }
  if (g_msg0_wait_stage == 1 && ms == 50 && g_current_thread == &host_thread_ui) {
    g_msg0_wait_stage = 2;
    g_current_thread = &host_thread_shell;
    CHECK((sweep_mode & (SWEEP_UI_MODE | SWEEP_UI_BUSY)) == (SWEEP_UI_MODE | SWEEP_UI_BUSY));
    const char *cmds[] = {"capture", "sd_list", "cal"};
    for (size_t i = 0; i < sizeof(cmds) / sizeof(cmds[0]); i++) {
      g_shell_out_len = 0;
      g_shell_out[0] = '\0';
      char buf[32];
      strcpy(buf, cmds[i]);
      VNAShell_executeLine(buf);
      CHECK(strcmp(g_shell_out, "err: busy\r\n") == 0);
      CHECK(g_enqueue_calls == 0);
      CHECK(shell_function == NULL);
    }
    g_current_thread = &host_thread_ui;
  } else if (g_msg0_wait_stage == 2 && ms == 50 && g_current_thread == &host_thread_ui) {
    g_msg0_wait_stage = 3;
    g_msg0_dismiss_calls++;
    g_current_thread = &host_thread_shell;
    char tcmd[32], rcmd[16];
    strcpy(tcmd, "touch 160 120");
    strcpy(rcmd, "release");
    VNAShell_executeLine(tcmd);
    VNAShell_executeLine(rcmd);
    CHECK(g_enqueue_calls == 0);
    CHECK(touch_remote == REMOTE_TAP);
    g_current_thread = &host_thread_ui;
  }
}

size_t streamWrite(void *s, const void *b, size_t n) {
  (void)b;
  CHECK(s != NULL); // Real ChibiOS dereferences s->vmt; NULL triggers HardFault
  if (g_touch_during_transfer) {
    CHECK(g_current_thread == &host_thread_ui);
    CHECK(!(sweep_mode & SWEEP_UI_MODE));
    CHECK(g_file_open);
    if (!g_transfer_bytes) {
      uint32_t expected_size = strlen(g_sd_text);
      CHECK(n == sizeof(expected_size) && !memcmp(b, &expected_size, n));
      handle_touch_interrupt();
    } else {
      CHECK(n == strlen(g_sd_text) && !memcmp(b, g_sd_text, n));
    }
    g_transfer_bytes += n;
  }
  g_stream_write_calls++;
  return n;
}

size_t streamRead(void *s, void *b, size_t n) {
  (void)b; (void)n;
  CHECK(s != NULL);
  g_stream_read_calls++;
  return 0;
}

int chvprintf(BaseSequentialStream *chp, const char *fmt, va_list ap) {
  CHECK(chp != NULL);
  if (g_shell_out_len >= sizeof(g_shell_out) - 1) return 0;
  int n = vsnprintf(g_shell_out + g_shell_out_len, sizeof(g_shell_out) - g_shell_out_len, fmt, ap);
  if (n > 0) {
    size_t add = (size_t)n;
    g_shell_out_len = (g_shell_out_len + add >= sizeof(g_shell_out)) ? sizeof(g_shell_out) - 1 : g_shell_out_len + add;
  }
  return n;
}

int lcd_printf(int x, int y, const char *fmt, ...) { (void)x; (void)y; (void)fmt; g_lcd_busy_at_msg = sweep_mode & SWEEP_UI_BUSY; return 0; }
int lcd_printfV(int x, int y, const char *fmt, ...) { (void)x; (void)y; (void)fmt; return 0; }
void lcd_fill(int x, int y, int w, int h) { (void)x; (void)y; (void)w; (void)h; }
void lcd_bulk(int x, int y, int w, int h) { (void)x; (void)y; (void)w; (void)h; }
void (lcd_bulk_continue)(int x, int y, int w, int h) { (void)x; (void)y; (void)w; (void)h; }
pixel_t *(lcd_get_cell_buffer)(void) { return spi_buffer; }
void lcd_bulk_finish(void) {}
void lcd_line(int x0, int y0, int x1, int y1) { (void)x0; (void)y0; (void)x1; (void)y1; }
void lcd_blitBitmap(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint8_t *b) { (void)x; (void)y; (void)w; (void)h; (void)b; }
int lcd_drawchar_size(uint8_t c, int x, int y, uint8_t s) { (void)c; (void)x; (void)y; (void)s; return 0; }
void lcd_drawfont(uint8_t c, int x, int y) { (void)c; (void)x; (void)y; }
void lcd_drawstring_size(const char *s, int x, int y, uint8_t z) { (void)s; (void)x; (void)y; (void)z; }
void lcd_read_memory(int x, int y, int w, int h, uint16_t *o) { (void)x; (void)y; (void)w; (void)h; (void)o; }
void lcd_init(void) {}
void lcd_clear_screen(void) {}
void lcd_set_foreground(uint16_t fg) { (void)fg; }
void lcd_set_background(uint16_t bg) { (void)bg; }
void lcd_set_colors(uint16_t fg, uint16_t bg) { (void)fg; (void)bg; }
void lcd_set_font(int t) { (void)t; }
void lcd_set_flip(bool f) { (void)f; }
void plot_init(void) {}
int plot_printf(char *str, int len, const char *fmt, ...) { (void)fmt; if (str && len > 0) str[0] = 0; return 0; }
int plot_printf_dot(char *str, int len, const char *fmt, ...) { (void)fmt; if (str && len > 0) { snprintf(str, (size_t)len, "1000 0.5 0.1\r\n"); return (int)strlen(str); } return 0; }
void plot_set_measure_mode(uint8_t m) { (void)m; }
uint16_t plot_get_measure_channels(void) { return 0; }
void draw_all(void) {
  CHECK(!g_file_open);
  g_draw_calls++;
}
void request_to_redraw(uint16_t m) { (void)m; }
void request_battery_redraw(void) {}
void request_to_draw_cells_behind_menu(void) {}
void request_to_draw_marker(uint16_t i) { (void)i; }
void redraw_marker(int8_t m) { (void)m; }
void set_area_size(uint16_t w, uint16_t h) { (void)w; (void)h; }
void update_grid(freq_t s, freq_t e) { (void)s; (void)e; }
const char *get_trace_typename(int t, int f) { (void)t; (void)f; return "LOGMAG"; }
const char *get_smith_format_names(int m) { (void)m; return "Re+Im"; }
const trace_info_t trace_info_list[MAX_TRACE_TYPE] = {{0}};
void marker_search(void) {}
void marker_search_dir(int16_t f, int16_t d) { (void)f; (void)d; }
int search_nearest_index(int x, int y, int t) { (void)x; (void)y; (void)t; return 0; }
int distance_to_index(int8_t t, uint16_t i, int16_t x, int16_t y) { (void)t; (void)i; (void)x; (void)y; return 0; }
void toogleStoredTrace(int t) { (void)t; }
uint8_t getStoredTraces(void) { return 0; }
float groupdelay_from_array(int i, const float *v) { (void)i; (void)v; return 0.0f; }
float real_cable_len = 0.0f;
void fft(float array[][2], const uint8_t dir) { (void)array; (void)dir; }
float vna_cbrtf(float v) { return cbrtf(v); }
void dsp_process(audio_sample_t *c, size_t l) { (void)c; (void)l; }

DSTATUS disk_initialize(BYTE p) { (void)p; return 0; }
FRESULT f_mount(FATFS *fs, const TCHAR *p, BYTE o) { (void)fs; (void)p; (void)o; g_sd_busy_at_mount = sweep_mode & SWEEP_UI_BUSY; return g_mount_res; }
FRESULT f_open(FIL *fp, const TCHAR *p, BYTE m) {
  (void)p;
  g_file_open = g_open_res == FR_OK;
  if (g_file_open) fp->obj.objsize = (m & FA_READ) ? strlen(g_sd_text) : 0;
  g_sd_pos = 0;
  g_sd_busy_at_open = sweep_mode & SWEEP_UI_BUSY;
  return g_open_res;
}
FRESULT f_read(FIL *fp, void *b, UINT btr, UINT *br) {
  (void)fp;
  g_sd_busy_at_read = sweep_mode & SWEEP_UI_BUSY;
  size_t len = strlen(g_sd_text);
  size_t rem = g_sd_pos < len ? len - g_sd_pos : 0;
  size_t n = btr < rem ? btr : rem;
  if (n > 0) memcpy(b, g_sd_text + g_sd_pos, n);
  g_sd_pos += n;
  if (br) *br = (UINT)n;
  return FR_OK;
}
FRESULT f_write(FIL *fp, const void *b, UINT btw, UINT *bw) {
  (void)fp; (void)b;
  g_sd_busy_at_write = sweep_mode & SWEEP_UI_BUSY;
  if (g_trigger_sweep_mode_capture) {
    // Capture/sd_list issued concurrently on shell thread during active UI SD write must enqueue (CMD_WAIT_MUTEX)
    g_trigger_sweep_mode_capture = false;
    thread_t *prev = g_current_thread;
    g_current_thread = &host_thread_shell;
    char cap[] = "capture";
    VNAShell_executeLine(cap);
    g_current_thread = prev;
  }
  if (bw) *bw = btw;
  return FR_OK;
}
FRESULT f_lseek(FIL *fp, FSIZE_t ofs) { (void)fp; (void)ofs; return FR_OK; }
FRESULT f_close(FIL *fp) { (void)fp; g_file_open = false; g_sd_busy_at_close = sweep_mode & SWEEP_UI_BUSY; return FR_OK; }
FRESULT f_opendir(DIR *dp, const TCHAR *p) { (void)dp; (void)p; g_dir_pos = 0; g_sd_busy_at_opendir = sweep_mode & SWEEP_UI_BUSY; return g_opendir_res; }
FRESULT f_closedir(DIR *dp) { (void)dp; g_sd_busy_at_closedir = sweep_mode & SWEEP_UI_BUSY; return FR_OK; }
FRESULT f_readdir(DIR *dp, FILINFO *fno) {
  if (g_dir_pos == 0 && fno) {
    g_dir_pos = 1;
    snprintf(fno->fname, sizeof(fno->fname), "TEST.%s", (dp && dp->pat) ? dp->pat : "S1P");
    fno->fattrib = 0;
    fno->fsize = 100;
    return FR_OK;
  }
  if (fno) fno->fname[0] = 0;
  return FR_OK;
}
FRESULT f_findnext(DIR *dp, FILINFO *fno) { (void)dp; if (fno) fno->fname[0] = 0; return FR_NO_FILE; }
FRESULT f_unlink(const TCHAR *p) { (void)p; return FR_OK; }

void palSetPadMode(GPIO_TypeDef *p, int b, uint32_t m) { (void)p; (void)b; (void)m; }
void startTimer(TIM_TypeDef *t, uint32_t p) { (void)t; (void)p; }
void initI2S(void *b, uint16_t c) { (void)b; (void)c; }
void initPal(void) {}
void initTimers(void) {}
void extStart(void) {}
void ext_channel_enable(uint16_t c, uint16_t m) { (void)c; (void)m; }
void adc_init(void) {}
uint16_t adc_single_read(uint32_t ch) {
  (void)ch;
  g_touch_poll_count++;
  if (g_touch_poll_count == g_release_on_poll) {
    thread_t *prev = g_current_thread;
    g_current_thread = &host_thread_shell;
    remote_touch_set(REMOTE_RELEASE, -1, -1);
    g_current_thread = prev;
  }
  return g_hw_touch_stat ? 2000 : 0;
}
void adc_start_analog_watchdog(void) {
  if (g_idle_command) {
    CHECK(sweep_mode & SWEEP_UI_MODE);
    char *command = g_idle_command;
    g_idle_command = NULL;
    g_current_thread = &host_thread_shell;
    VNAShell_executeLine(command);
    g_current_thread = &host_thread_ui;
  }
}
void adc_stop_analog_watchdog(void) {}
int16_t adc_vbat_read(void) { return 4000; }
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
uint32_t rtc_get_FAT(void) { return 0x28837CC2u; }
float rtc_get_cal(void) { return 0.0f; }
void rtc_set_cal(float p) { (void)p; }
uint32_t rtc_get_tr_bin(void) { return 0; }
uint32_t rtc_get_dr_bin(void) { return 0; }
void rtc_set_time(uint32_t d, uint32_t t) { (void)d; (void)t; }
int flash_erase_pages(uint32_t a, uint32_t s) { (void)a; (void)s; return 0; }
int flash_program_half_word_buffer(uint16_t *d, uint16_t *s, uint16_t sz) { memcpy(d, s, sz); return 0; }
void vna_fft(float *d, int l, int dir) { (void)d; (void)l; (void)dir; }
void vna_sincosf(float a, float *s, float *c) { *s = sinf(a * 6.2831853f); *c = cosf(a * 6.2831853f); }
float vna_expf(float x) { return expf(x); }
void wait_dsp(uint16_t n) { (void)n; g_sweep_busy_at_sample = sweep_mode & SWEEP_UI_BUSY; }
void reset_dsp_accumerator(void) {}
void calculate_gamma(float *g) { g[0] = 0.0f; g[1] = 0.0f; }
void fetch_amplitude(float *g) { g[0] = 1.0f; g[1] = 0.0f; }
void fetch_amplitude_ref(float *g) { g[0] = 1.0f; g[1] = 0.0f; }
void generate_DSP_Table(int32_t o) { (void)o; }

static void reset_wi12_state(void) {
  sweep_mode = SWEEP_ENABLE;
  props_mode = DOMAIN_FREQ;
  sweep_points = 101;
  p_sweep = 101;
  frequency0 = 50000;
  frequency1 = 900000000;
  shell_stream = (BaseSequentialStream *)&SDU1;
  shell_quiet_thread = NULL;
  shell_function = NULL;
  g_sys_lock_depth = 0;
  g_enqueue_calls = 0;
  g_while_parked = NULL;
  g_idle_command = NULL;
  g_wfi_calls = 0;
  ui_handling_input = false;
  g_touch_during_transfer = g_file_open = false;
  g_transfer_bytes = g_draw_calls = 0;
  g_preempt_shell_on_sleep = false;
  g_preempt_seen_nonnull_stream = false;
  g_preempt_shell_calls = 0;
  g_shell_out_len = 0;
  g_shell_out[0] = '\0';
  g_stream_write_calls = 0;
  g_stream_read_calls = 0;
  g_mount_res = FR_OK;
  g_open_res = FR_OK;
  g_opendir_res = FR_OK;
  g_sd_pos = 0;
  g_dir_pos = 0;
  g_sd_busy_at_mount = g_sd_busy_at_open = g_sd_busy_at_read = g_sd_busy_at_write = g_sd_busy_at_close = 0;
  g_sd_busy_at_opendir = g_sd_busy_at_closedir = g_lcd_busy_at_msg = g_sweep_busy_at_sample = 0;
  g_trigger_sweep_mode_capture = false;
  g_hw_touch_stat = 0;
  g_touch_poll_count = 0;
  g_release_on_poll = -1;
  g_msg0_wait_stage = 0;
  g_msg0_dismiss_calls = 0;
  host_gpioa.IDR = 0;
  last_button = 0;
  touch_remote = REMOTE_NONE;
  last_touch_status = 0;
  last_touch_x = 0;
  last_touch_y = 0;
  ui_mode = UI_NORMAL;
  g_current_thread = &host_thread_shell;
}

static void test_shell_stream_and_args_concurrency(void) {
  reset_wi12_state();

  // Seed shell thread's global shell_line / shell_args / shell_nargs beforehand
  strcpy(shell_line, "edelay s11 12");
  const VNAShellCommand *pre = VNAShell_parceLine(shell_line);
  CHECK(pre != NULL && shell_nargs == 3 && strcmp(shell_args[0], "edelay") == 0);
  CHECK(strcmp(shell_args[1], "s11") == 0 && strcmp(shell_args[2], "12") == 0);

  // Thread1 runs VNAShell_executeCMDLine("msg 150 Step1 SYN23") and gets preempted during msg sleep
  g_current_thread = &host_thread_ui;
  g_preempt_shell_on_sleep = true;
  char cmd1[64];
  strcpy(cmd1, "msg 150 Step1 SYN23");
  VNAShell_executeCMDLine(cmd1);

  CHECK(g_preempt_shell_calls == 1);
  CHECK(g_preempt_seen_nonnull_stream == true);
  CHECK(g_stream_write_calls >= 1);
  CHECK(g_stream_read_calls >= 1);
  CHECK(strstr(g_shell_out, "1.2.50") != NULL); // shell_thread "version" output was NOT suppressed
  CHECK(shell_quiet_thread == NULL);
  CHECK(shell_stream == (BaseSequentialStream *)&SDU1);

  // Thread1 subsequent script line ("edelay s21 55") works while Thread1 shell_printf resumes afterward
  g_shell_out_len = 0;
  g_shell_out[0] = '\0';
  char cmd2[64];
  strcpy(cmd2, "edelay s21 55");
  VNAShell_executeCMDLine(cmd2);
  CHECK(fabsf(current_props._electrical_delay[1] - 55e-12f) < 1e-18f);
  CHECK(g_shell_out_len == 0);
  shell_printf("AFTER\n");
  CHECK(strcmp(g_shell_out, "AFTER\n") == 0);

  // sd_card_load_config leaves shell_stream intact and guards SWEEP_UI_BUSY (including on mount failure)
  g_mount_res = FR_NOT_READY;
  CHECK(sd_card_load_config() == FALSE);
  CHECK((sweep_mode & SWEEP_UI_BUSY) == 0);

  g_mount_res = FR_OK;
  g_sd_text = "msg 10 Hi Hdr\npower 2\n";
  g_preempt_shell_on_sleep = true;
  g_shell_out_len = 0;
  g_shell_out[0] = '\0';
  CHECK(sd_card_load_config() == TRUE);
  CHECK(g_sd_busy_at_mount != 0 && g_sd_busy_at_open != 0 && g_sd_busy_at_read != 0 && g_sd_busy_at_close != 0);
  CHECK((sweep_mode & SWEEP_UI_BUSY) == 0);
  CHECK(current_props._power == 2u);
  CHECK(strstr(g_shell_out, "1.2.50") != NULL);

  // Defensive NULL shell_stream guards
  shell_stream = NULL;
  uint8_t rb = 0;
  shell_write("abc", 3);
  CHECK(shell_read(&rb, 1) == 0);
  CHECK(shell_printf("noop") == 0);

  printf("PASS: WI-12 shell_quiet_thread, script_args isolation, and NULL stream guards\n");
}

static void test_ui_busy_mutex_and_sd_hooks(void) {
  reset_wi12_state();

  // 1. During SWEEP_UI_BUSY, gated commands return "err: busy" immediately without parking shell_thread
  const char *gated_cmds[] = {"capture", "sd_list", "sd_read X", "sd_delete X", "recall 0", "refresh on", "freq 1000000", "sweep 1000000 2000000", "cal"};
  for (size_t i = 0; i < sizeof(gated_cmds) / sizeof(gated_cmds[0]); i++) {
    char buf[64];
    strcpy(buf, gated_cmds[i]);
    const VNAShellCommand *scp = VNAShell_parceLine(buf);
    CHECK(scp != NULL && (scp->flags & CMD_WAIT_MUTEX) && !(scp->flags & CMD_RUN_IN_UI_ANYTIME));
    g_enqueue_calls = 0;
    shell_function = NULL;
    g_shell_out_len = 0;
    g_shell_out[0] = '\0';
    sweep_mode = SWEEP_ENABLE | SWEEP_UI_MODE | SWEEP_UI_BUSY;
    strcpy(buf, gated_cmds[i]);
    VNAShell_executeLine(buf);
    CHECK(g_enqueue_calls == 0);
    CHECK(shell_function == NULL);
    CHECK(strcmp(g_shell_out, "err: busy\r\n") == 0);
  }
  // Outside SWEEP_UI_MODE/SWEEP_UI_BUSY, CMD_WAIT_MUTEX commands still enqueue normally
  {
    char cal_buf[16];
    strcpy(cal_buf, "cal");
    g_enqueue_calls = 0;
    sweep_mode = SWEEP_ENABLE;
    VNAShell_executeLine(cal_buf);
    CHECK(g_enqueue_calls == 1);
    shell_function = NULL;
  }

  // Anti-deadlock invariant: touch, release, pause, resume, time remain unblocked during SWEEP_UI_MODE | SWEEP_UI_BUSY
  const char *anytime_cmds[] = {"touch 10 20", "release 10 20", "pause", "resume", "time"};
  for (size_t i = 0; i < sizeof(anytime_cmds) / sizeof(anytime_cmds[0]); i++) {
    char buf[64];
    strcpy(buf, anytime_cmds[i]);
    g_enqueue_calls = 0;
    sweep_mode = SWEEP_ENABLE | SWEEP_UI_MODE | SWEEP_UI_BUSY;
    VNAShell_executeLine(buf);
    CHECK(g_enqueue_calls == 0);
  }

  // 2. ui_save_file sets SWEEP_UI_BUSY across sweep+FatFs (rejecting concurrent capture with "err: busy") and clears before ui_message_box
  reset_wi12_state();
  sweep_mode = SWEEP_UI_MODE;
  props_mode = DOMAIN_TIME;
  g_current_thread = &host_thread_ui;
  g_trigger_sweep_mode_capture = true;
  ui_save_file("OUT", FMT_S1P_FILE);
  CHECK(g_sweep_busy_at_sample != 0);
  CHECK(g_sd_busy_at_mount != 0 && g_sd_busy_at_write != 0 && g_sd_busy_at_close != 0);
  CHECK(g_enqueue_calls == 0 && shell_function == NULL);
  CHECK(strcmp(g_shell_out, "err: busy\r\n") == 0);
  CHECK(g_lcd_busy_at_msg == 0);    // SWEEP_UI_BUSY cleared BEFORE ui_message_box
  CHECK((sweep_mode & SWEEP_UI_BUSY) == 0);

  // 3. browser_draw_page & browser_open_file guard SWEEP_UI_BUSY cleanly on both normal & error paths
  reset_wi12_state();
  sweep_mode = SWEEP_UI_MODE;
  g_opendir_res = FR_NO_PATH;
  ui_mode_browser(FMT_S1P_FILE);
  CHECK(g_lcd_busy_at_msg == 0);
  CHECK((sweep_mode & SWEEP_UI_BUSY) == 0);

  reset_wi12_state();
  sweep_mode = SWEEP_UI_MODE;
  g_sd_text = "BAD";
  ui_mode_browser(FMT_S1P_FILE);
  CHECK(g_sd_busy_at_opendir != 0 && g_sd_busy_at_closedir != 0);
  CHECK((sweep_mode & SWEEP_UI_BUSY) == 0);
  g_trigger_sweep_mode_capture = false;
  browser_open_file(0);
  CHECK(g_sd_busy_at_mount != 0 && g_sd_busy_at_open != 0 && g_sd_busy_at_close != 0);
  CHECK(g_lcd_busy_at_msg == 0);    // Format err ui_message_box runs with SWEEP_UI_BUSY cleared!
  CHECK((sweep_mode & SWEEP_UI_BUSY) == 0);

  printf("PASS: WI-12 SWEEP_UI_BUSY blocks SPI/SD bypass while keeping touch/release/pause/resume/time unblocked\n");
}

static void test_remote_touch_concurrency(void) {
  reset_wi12_state();
  g_current_thread = &host_thread_ui;

  // Case A: touch_start_watchdog does NOT clobber unconsumed REMOTE_PRESS
  remote_touch_set(REMOTE_PRESS, 120, 80);
  touch_status_flag &= ~TOUCH_INTERRUPT_ENABLED;
  touch_start_watchdog();
  CHECK(touch_check() == EVT_TOUCH_PRESSED);
  int tx = -1, ty = -1;
  touch_position(&tx, &ty);
  CHECK(tx == 120 && ty == 80);

  // Asynchronous release inside touch_wait_release
  g_touch_poll_count = 0;
  g_release_on_poll = 3;
  touch_wait_release();
  CHECK(last_touch_status == 0);
  touch_start_watchdog();
  CHECK(touch_remote == REMOTE_NONE);

  // Case B: Fast remote press+release BEFORE Thread1 calls touch_check (REMOTE_TAP) is NOT dropped
  reset_wi12_state();
  remote_touch_set(REMOTE_PRESS, 275, 44);
  remote_touch_set(REMOTE_RELEASE, 200, 200); // release happens before Thread1 polls touch!
  remote_touch_set(REMOTE_RELEASE, 10, 10);   // Opus N6: duplicate release preserves REMOTE_TAP & press coords!
  CHECK(touch_remote == REMOTE_TAP);
  CHECK(touch_check() == EVT_TOUCH_PRESSED);
  tx = -1; ty = -1;
  touch_position(&tx, &ty);
  CHECK(tx == 275 && ty == 44); // original press coordinates preserved!
  touch_wait_release();         // consumes REMOTE_RELEASE immediately without hanging!
  CHECK(last_touch_status == 0);

  printf("PASS: WI-12 remote_touch_set preserves fast taps and never clobbers pending presses\n");
}

static void test_load_cmd_msg0_unblocked_by_remote_touch(void) {
  reset_wi12_state();
  sweep_mode = SWEEP_ENABLE | SWEEP_UI_MODE;
  g_sd_text = "msg 0 TapToContinue Step\nedelay s21 33\n";
  g_current_thread = &host_thread_ui;
  ui_mode_browser(FMT_CMD_FILE);
  CHECK((sweep_mode & SWEEP_UI_BUSY) == 0);
  g_msg0_wait_stage = 1;
  browser_open_file(0);
  CHECK(g_msg0_wait_stage == 3 && g_msg0_dismiss_calls == 1);
  CHECK(fabsf(current_props._electrical_delay[1] - 33e-12f) < 1e-18f);
  CHECK((sweep_mode & SWEEP_UI_BUSY) == 0);
  printf("PASS: WI-12 load_cmd msg 0 rejects capture/sd_list/cal with err: busy and unblocks on remote touch\n");
}

static void begin_file_work(void) {
  shell_ui_claim(SWEEP_UI_BUSY);
  shell_ui_release_sd();
}

// The mock can leave a shell callback queued and run the two real sweep-thread
// iterations separately. Inject at the end of an otherwise idle UI poll.
static void test_idle_workspace_admission(void) {
  for (int browser = 0; browser <= 1; browser++) {
    reset_wi12_state();
    sweep_mode = 0;
    g_current_thread = &host_thread_ui;
    if (browser) ui_mode_browser(FMT_S1P_FILE);
    g_sd_text = "unchanged file contents";
    char read[] = "sd_read test";
    g_idle_command = read;
    touch_status_flag &= ~TOUCH_INTERRUPT_ENABLED;
    thread1_loop_step();
    CHECK(!g_idle_command && g_enqueue_calls == 1 && shell_function == cmd_sd_read);
    CHECK(g_wfi_calls == 1);
    CHECK(g_stream_write_calls == 0 && !g_file_open && !g_shell_out_len);
    g_touch_during_transfer = true;
    thread1_loop_step();
    CHECK(!shell_function && g_wake_result == MSG_OK && g_wfi_calls == 1);
    CHECK(g_transfer_bytes == sizeof(uint32_t) + strlen(g_sd_text));
    CHECK(!g_file_open && !g_shell_out_len);
  }
}

static void press_local_lever(void) {
  host_gpioa.IDR = BUTTON_PUSH;
  handle_button_interrupt(0);
  ui_process();
}

static void finish_local_input_with_config_waiting(void) {
  press_local_lever();
  CHECK(ui_mode == UI_MENU && shell_function == cmd_config && g_wake_result == 99);
  host_gpioa.IDR = 0;
  thread1_loop_step();
}

static void consume_remote_press(void) {
  remote_touch_set(REMOTE_PRESS, 100, 100);
  CHECK(touch_check() == EVT_TOUCH_PRESSED);
}

static void test_workspace_handoff(void) {
  reset_wi12_state();
  sweep_mode = 0;
  g_while_parked = thread1_loop_step;
  g_touch_during_transfer = true;
  g_sd_text = "known file contents";
  char read[] = "sd_read test";
  VNAShell_executeLine(read);
  CHECK(g_wake_result == MSG_OK && !g_file_open);
  CHECK(g_transfer_bytes == sizeof(uint32_t) + strlen(g_sd_text));
  CHECK(operation_requested == OP_NONE && g_draw_calls == 1);

  // A normal physical UI pass lets read-only queued commands keep their normal reply.
  reset_wi12_state();
  sweep_mode = SWEEP_UI_MODE;
  g_while_parked = thread1_loop_step;
  char data[] = "data 0";
  VNAShell_executeLine(data);
  CHECK(g_wake_result == MSG_OK && g_enqueue_calls == 1);
  CHECK(strstr(g_shell_out, "err: busy") == NULL);

  // A local input handler can wait indefinitely. Release queued workspace
  // operations before that wait, but let ordinary config complete afterwards.
  reset_wi12_state();
  sweep_mode = SWEEP_UI_MODE;
  g_while_parked = press_local_lever;
  char list[] = "sd_list";
  VNAShell_executeLine(list);
  CHECK(g_enqueue_calls == 1 && g_wake_result == MSG_RESET && !shell_function);
  CHECK(!strcmp(g_shell_out, "err: busy\r\n") && ui_mode == UI_MENU);
  char capture[] = "capture";
  VNAShell_executeLine(capture);
  CHECK(g_enqueue_calls == 1 && !shell_function && g_stream_write_calls == 0);

  reset_wi12_state();
  sweep_mode = SWEEP_UI_MODE;
  g_while_parked = finish_local_input_with_config_waiting;
  char query_config[] = "config";
  VNAShell_executeLine(query_config);
  CHECK(g_wake_result == MSG_OK && strstr(g_shell_out, "usage: config"));

  // A config queued just before a remote press must release the host for its
  // matching release. Cancellation must work before the handler blocks.
  reset_wi12_state();
  sweep_mode = SWEEP_UI_MODE;
  g_while_parked = consume_remote_press;
  char pending_config[] = "config";
  VNAShell_executeLine(pending_config);
  CHECK(g_enqueue_calls == 1 && g_wake_result == MSG_RESET && !shell_function);
  CHECK(!strcmp(g_shell_out, "err: busy\r\n"));

  // A pending config is released for retry if the UI enters file I/O.
  reset_wi12_state();
  sweep_mode = SWEEP_UI_MODE;
  g_while_parked = begin_file_work;
  char cfg[] = "config flip 1";
  VNAShell_executeLine(cfg);
  CHECK(g_wake_result == MSG_RESET && shell_function == NULL);
  CHECK(!strcmp(g_shell_out, "err: busy\r\n"));
  CHECK(g_draw_calls == 0);

  // A remote interaction leaves the console available for release/retry.
  reset_wi12_state();
  sweep_mode = SWEEP_UI_MODE;
  remote_touch_set(REMOTE_PRESS, 100, 100);
  CHECK(touch_check() == EVT_TOUCH_PRESSED);
  char query[] = "config";
  VNAShell_executeLine(query);
  CHECK(g_enqueue_calls == 0 && !strcmp(g_shell_out, "err: busy\r\n"));
  char release[] = "release";
  VNAShell_executeLine(release);
  CHECK(g_enqueue_calls == 0);
  thread1_loop_step();
  CHECK(!(sweep_mode & SWEEP_REMOTE_MODAL));

  // Remote input queued while a timed physical dialog sleeps can wait normally.
  reset_wi12_state();
  sweep_mode = SWEEP_UI_MODE | SWEEP_REMOTE_MODAL;
  g_touch_in_timed_dialog = true;
  ui_message_box(NULL, "Waiting", 2000);
  CHECK(!g_touch_in_timed_dialog && !(sweep_mode & SWEEP_REMOTE_MODAL));

  // A flip inside a script flushes the full draw only after file closure.
  reset_wi12_state();
  config._vna_mode &= ~(1u << VNA_MODE_FLIP_DISPLAY);
  g_sd_text = "config flip 1\nedelay s21 55\n";
  CHECK(sd_card_load_config());
  CHECK(g_draw_calls == 1 && !g_file_open && !flip_redraw_pending);
  CHECK(fabsf(current_props._electrical_delay[1] - 55e-12f) < 1e-18f);
}

static void test_power_breaks_sweep(void) {
  reset_wi12_state();
  current_props._power = 0;
  operation_requested = OP_NONE;
  char power[] = "power 2";
  VNAShell_executeLine(power);
  CHECK(shell_function == cmd_power && (operation_requested & OP_CONSOLE));
  CHECK(current_props._power == 0);
  thread1_loop_step();
  CHECK(!shell_function && current_props._power == 2 && !g_wfi_calls);
}

int main(void) {
  test_power_breaks_sweep();
  test_idle_workspace_admission();
  test_workspace_handoff();
  test_shell_stream_and_args_concurrency();
  test_ui_busy_mutex_and_sd_hooks();
  test_remote_touch_concurrency();
  test_load_cmd_msg0_unblocked_by_remote_touch();
  printf("test_wi12_shell_ui_concurrency: all checks passed\n");
  return 0;
}
