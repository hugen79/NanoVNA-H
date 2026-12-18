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

static char g_shell_out[4096];
static size_t g_shell_out_len;
static msg_t host_stream_put(void *ip, uint8_t b) {
  (void)ip;
  if (g_shell_out_len + 1 < sizeof(g_shell_out)) {
    g_shell_out[g_shell_out_len++] = (char)b;
    g_shell_out[g_shell_out_len] = 0;
  }
  return MSG_OK;
}
static size_t host_stream_write(void *ip, const uint8_t *bp, size_t n) {
  (void)ip;
  for (size_t i = 0; i < n; i++) host_stream_put(NULL, bp[i]);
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
static void reset_shell_capture(void) {
  g_shell_out_len = 0;
  g_shell_out[0] = 0;
}

typedef struct {
  size_t ud_size;
  const uint8_t *ud_string;
} USBDescriptor;

typedef struct { int dummy; } USBInEndpointState;
typedef struct { int dummy; } USBOutEndpointState;
typedef struct {
  uint32_t ep_mode;
  void *setup_cb;
  void (*in_cb)(void);
  void (*out_cb)(void);
  uint16_t in_maxsize;
  uint16_t out_maxsize;
  USBInEndpointState *in_state;
  USBOutEndpointState *out_state;
} USBEndpointConfig;
typedef int usbevent_t;
typedef struct {
  void (*event_cb)(USBDriver *usbp, usbevent_t event);
  const USBDescriptor *(*get_descriptor_cb)(USBDriver *usbp, uint8_t dtype, uint8_t dindex, uint16_t lang);
  bool (*requests_hook_cb)(USBDriver *usbp);
  void (*sof_cb)(USBDriver *usbp);
} RealUSBConfig;
typedef struct {
  USBDriver *usbp;
  uint8_t bulk_in;
  uint8_t bulk_out;
  uint8_t int_in;
} RealSerialUSBConfig;

#define CH_KERNEL_MAJOR              4
#define CH_KERNEL_MINOR              0
#define CH_KERNEL_PATCH              0

#define USB_DESCRIPTOR_DEVICE        1
#define USB_DESCRIPTOR_CONFIGURATION 2
#define USB_DESCRIPTOR_STRING        3
#define USB_EP_MODE_TYPE_BULK        2
#define USB_EP_MODE_TYPE_INTR        3
#define USB_EVENT_RESET              1
#define USB_EVENT_ADDRESS            2
#define USB_EVENT_CONFIGURED         3
#define USB_EVENT_SUSPEND            4
#define USB_EVENT_WAKEUP             5
#define USB_EVENT_STALLED            6
#define USB_DESC_BYTE(b) (uint8_t)(b)
#define USB_DESC_BCD(b) (uint8_t)((b) & 0xFF), (uint8_t)(((b) >> 8) & 0xFF)
#define USB_DESC_WORD(w) (uint8_t)((w) & 0xFF), (uint8_t)(((w) >> 8) & 0xFF)
#define USB_DESC_DEVICE(a,b,c,d,e,f,g,h,i,j,k,l) 18,1,0,0,b,c,d,e,0,0,0,0,0,0,i,j,k,l
#define USB_DESC_CONFIGURATION(a,b,c,d,e,f) 9,2,USB_DESC_WORD(a),b,c,d,e,f
#define USB_DESC_INTERFACE(a,b,c,d,e,f,g) 9,4,a,b,c,d,e,f,g
#define USB_DESC_ENDPOINT(a,b,c,d) 7,5,a,b,USB_DESC_WORD(c),d
#define usbInitEndpointI(u,ep,cfg) do { (void)(u); (void)(ep); (void)(cfg); } while (0)
#define chSysLockFromISR() do {} while (0)
#define chSysUnlockFromISR() do {} while (0)
#define osalSysLockFromISR() do {} while (0)
#define osalSysUnlockFromISR() do {} while (0)
static void sduDataTransmitted(void) {}
static void sduDataReceived(void) {}
static void sduInterruptTransmitted(void) {}
static bool sduRequestsHook(USBDriver *usbp) { (void)usbp; return false; }
static void sduSOFHookI(SerialUSBDriver *sdup) { (void)sdup; }

static uint32_t g_host_mcu_uid[3] = { 0x11223344u, 0x55667788u, 0x99AABBCcu };
#define STM32_MCU_UID_BASE ((uintptr_t)g_host_mcu_uid)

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
#define MENU_ZH 1
#include "../../ui.c"
#define USBConfig RealUSBConfig
#define SerialUSBConfig RealSerialUSBConfig
#define usbcfg real_usbcfg
#define serusbcfg real_serusbcfg
#define SDU1 real_SDU1
#include "../../usbcfg.c"
#undef USBConfig
#undef SerialUSBConfig
#undef usbcfg
#undef serusbcfg
#undef SDU1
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
pixel_t foreground_color = 0;
pixel_t background_color = 0;
uint8_t touch_cal_status = 0;
int16_t adc_vbat_value = 4000;
const uint8_t x5x7_bits[256 * 8] = {0};
const uint8_t x6x10_bits[256 * 10] = {0};
const uint8_t numfont16x22[20 * 11] = {0};

static uint8_t g_sd_buf[16384];
static size_t  g_sd_size = 0;
static size_t  g_sd_pos = 0;
static FRESULT g_sd_read_res = FR_OK;
static FRESULT g_close_res = FR_OK;
static bool g_unmount_seen;

static void sd_load_text(const char *txt) {
  g_sd_size = strlen(txt);
  CHECK(g_sd_size < sizeof(g_sd_buf));
  memcpy(g_sd_buf, txt, g_sd_size);
  g_sd_pos = 0;
  g_sd_read_res = FR_OK;
}

static int  g_msg_calls = 0;
static int  g_draw_clobber_bytes = 2048;
static char g_msg_texts[16][64];
static char g_msg_headers[16][64];

static void clobber_draw_region(void) {
  // Simulate worst-case non-cell1 drawing/render touching spi_buffer[0..g_draw_clobber_bytes)
  CHECK((size_t)g_draw_clobber_bytes <= sizeof(spi_buffer));
  memset(spi_buffer, 0xAA, (size_t)g_draw_clobber_bytes);
}

int lcd_printf(int x, int y, const char *fmt, ...) {
  (void)x; (void)y;
  clobber_draw_region();
  if (strcmp(fmt, "%s") == 0) {
    va_list ap;
    va_start(ap, fmt);
    const char *s = va_arg(ap, const char *);
    if (g_msg_calls < 16 && s) {
      if (y < LCD_HEIGHT / 2 - 20) {
        snprintf(g_msg_headers[g_msg_calls], 64, "%s", s);
      } else {
        snprintf(g_msg_texts[g_msg_calls], 64, "%s", s);
        g_msg_calls++;
      }
    }
    va_end(ap);
  }
  return 0;
}
int lcd_printfV(int x, int y, const char *fmt, ...) { (void)x; (void)y; (void)fmt; return 0; }
void lcd_fill(int x, int y, int w, int h) { (void)x; (void)y; (void)w; (void)h; }
static unsigned glyph_count;
int lcd_drawchar(uint8_t c, int x, int y) { (void)c; (void)x; (void)y; return FONT_WIDTH; }
void lcd_bulk(int x, int y, int w, int h) {
  if (w == Z_SIZE && h == Z_SIZE) {
    CHECK(x >= 0 && x + w <= LCD_WIDTH && y >= 0 && y + h <= LCD_HEIGHT);
    ++glyph_count;
  }
  clobber_draw_region();
}
void (lcd_bulk_continue)(int x, int y, int w, int h) { (void)x; (void)y; (void)w; (void)h; }
pixel_t *(lcd_get_cell_buffer)(void) { return spi_buffer; }
void lcd_bulk_finish(void) {}
void lcd_line(int x0, int y0, int x1, int y1) { (void)x0; (void)y0; (void)x1; (void)y1; }
void lcd_blitBitmap(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint8_t *b) {
  (void)x; (void)y; (void)w; (void)h; (void)b;
  clobber_draw_region();
}
int lcd_drawchar_size(uint8_t ch, int x, int y, uint8_t s) { (void)ch; (void)x; (void)y; (void)s; clobber_draw_region(); return 0; }
void lcd_drawfont(uint8_t ch, int x, int y) { (void)ch; (void)x; (void)y; clobber_draw_region(); }
void lcd_drawstring_size(const char *s, int x, int y, uint8_t sz) { (void)s; (void)x; (void)y; (void)sz; }
void lcd_read_memory(int x, int y, int w, int h, uint16_t *out) { (void)x; (void)y; (void)w; (void)h; (void)out; }
void lcd_init(void) {}
void lcd_clear_screen(void) {}
void lcd_set_foreground(uint16_t fg) { (void)fg; }
void lcd_set_background(uint16_t bg) { (void)bg; }
void lcd_set_colors(uint16_t fg, uint16_t bg) { (void)fg; (void)bg; }
void lcd_set_font(int t) { (void)t; }
void lcd_set_flip(bool f) { (void)f; }

// Keep ui_message_box tracking calls cleanly per invocation
static int g_raw_lcd_draws = 0;
void host_wfi_hook(void) { (void)g_raw_lcd_draws; wait_count = 0; }

DSTATUS disk_initialize(BYTE pdrv) { (void)pdrv; return 0; }
FRESULT f_mount(FATFS *fs, const TCHAR *path, BYTE opt) {
  (void)path; (void)opt;
  if (fs == NULL) g_unmount_seen = true;
  return FR_OK;
}
FRESULT f_open(FIL *fp, const TCHAR *path, BYTE mode) { (void)fp; (void)path; (void)mode; g_sd_pos = 0; return FR_OK; }
FRESULT f_read(FIL *fp, void *buff, UINT btr, UINT *br) {
  (void)fp;
  if (g_sd_read_res != FR_OK) { if (br) *br = 0; return g_sd_read_res; }
  size_t rem = g_sd_pos < g_sd_size ? g_sd_size - g_sd_pos : 0;
  size_t n = btr < rem ? btr : rem;
  if (n > 0) memcpy(buff, g_sd_buf + g_sd_pos, n);
  g_sd_pos += n;
  if (br) *br = (UINT)n;
  return FR_OK;
}
FRESULT f_write(FIL *fp, const void *b, UINT btw, UINT *bw) { (void)fp; (void)b; (void)btw; if (bw) *bw = 0; return FR_OK; }
FRESULT f_lseek(FIL *fp, FSIZE_t ofs) { (void)fp; if (ofs > g_sd_size) return FR_INT_ERR; g_sd_pos = (size_t)ofs; return FR_OK; }
FRESULT f_close(FIL *fp) { (void)fp; return g_close_res; }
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

static void reset_host_state(void) {
  load_default_properties();
  shell_stream = NULL;
  config._vna_mode = 0;
  config._bandwidth = 0;
  config._harmonic_freq_threshold = FREQUENCY_THRESHOLD;
  sweep_points = 21u;
  frequency0 = 1000000u;
  frequency1 = 21000000u;
  update_frequencies();
  g_msg_calls = 0;
  memset(g_msg_texts, 0, sizeof(g_msg_texts));
  memset(g_msg_headers, 0, sizeof(g_msg_headers));
  reset_dsp_accumerator();
  g_close_res = FR_OK;
  g_unmount_seen = false;
}

static void test_syn23_script_draw_isolation(void) {
  // 12-line script alternating msg (triggers draw clobber of spi_buffer[0..2048)) and config commands,
  // exercising CRLF, LF, blank lines, and final command without trailing newline.
  reset_host_state();
  uint8_t fs_sentinel[sizeof(FATFS) + sizeof(FIL)];
  for (size_t i = 0; i < sizeof(fs_sentinel); i++)
    fs_sentinel[i] = (uint8_t)(0x33u ^ (uint8_t)i);
  memcpy((uint8_t *)fs_file, fs_sentinel, sizeof(fs_sentinel));

  const char *script =
    "msg 1 Line1 Hdr1\r\n"
    "sweep 2000000 10000000\n"
    "\r\n"
    "msg 1 Line2 Hdr2\n"
    "power 0\r\n"
    "msg 1 Line3 Hdr3\r"
    "edelay s11 1000\n"
    "msg 1 Line4 Hdr4\r\n"
    "s21offset 3.5\n"
    "msg 1 Line5 Hdr5\n"
    "threshold 290000000\n"
    "msg 1 Line6 Hdr6\n"
    "power 2";
  sd_load_text(script);
  FILINFO fno;
  memset(&fno, 0, sizeof(fno));
  CHECK(load_cmd(fs_file, &fno, FMT_CMD_FILE) == NULL);

  // Every msg header and text string stayed intact even as draw clobbered spi_buffer[0..2048)
  CHECK(g_msg_calls == 6);
  for (int i = 0; i < 6; i++) {
    char exp_hdr[16], exp_txt[16];
    snprintf(exp_hdr, sizeof(exp_hdr), "Hdr%d", i + 1);
    snprintf(exp_txt, sizeof(exp_txt), "Line%d", i + 1);
    CHECK(strcmp(g_msg_headers[i], exp_hdr) == 0);
    CHECK(strcmp(g_msg_texts[i], exp_txt) == 0);
  }
  // All interleaved and trailing (no-EOL) measurement/config lines executed in order
  CHECK(frequency0 == 2000000u && frequency1 == 10000000u);
  CHECK(fabsf(current_props._electrical_delay[0] - 1e-9f) < 1e-12f);
  CHECK(fabsf(current_props._s21_offset - 3.5f) < 1e-5f);
  CHECK(config._harmonic_freq_threshold == 290000000u);
  CHECK(current_props._power == 2u);
  // FatFs fs_file and fs_volume tail region remained untouched
  CHECK(memcmp((uint8_t *)fs_file, fs_sentinel, sizeof(fs_sentinel)) == 0);

  // sd_card_load_config also survives msg draw clobbering [0..2048)
  reset_host_state();
  memcpy((uint8_t *)fs_file, fs_sentinel, sizeof(fs_sentinel));
  sd_load_text("msg 1 BootMsg CfgHdr\n\npower 3\nsweep 5000000 55000000");
  CHECK(sd_card_load_config() == TRUE);
  CHECK(g_msg_calls == 1);
  CHECK(strcmp(g_msg_headers[0], "CfgHdr") == 0);
  CHECK(strcmp(g_msg_texts[0], "BootMsg") == 0);
  CHECK(current_props._power == 3u);
  CHECK(frequency0 == 5000000u && frequency1 == 55000000u);
  CHECK(memcmp((uint8_t *)fs_file, fs_sentinel, sizeof(fs_sentinel)) == 0);

  // A command can straddle two reads, but cannot exceed its line buffer.
  char script_edge[300];
  memset(script_edge, '\n', 253);
  strcpy(script_edge + 253, "power 1");
  sd_load_text(script_edge);
  CHECK(load_cmd(fs_file, &fno, FMT_CMD_FILE) == NULL);
  CHECK(current_props._power == 1);
  memset(script_edge, ' ', 128);
  memcpy(script_edge, "power 3", 7);
  script_edge[128] = 0;
  sd_load_text(script_edge);
  CHECK(load_cmd(fs_file, &fno, FMT_CMD_FILE) != NULL);
  CHECK(current_props._power == 1);
  script_edge[64] = 0;
  sd_load_text(script_edge);
  CHECK(!sd_card_load_config() && current_props._power == 1);

  // Read error propagates cleanly from load_cmd
  sd_load_text("power 1\n");
  g_sd_read_res = FR_DISK_ERR;
  CHECK(load_cmd(fs_file, &fno, FMT_CMD_FILE) != NULL);
}

static void format_uid_str(char out[USB_SERIAL_STRING_SIZE + 1], const USBDescriptor *d) {
  CHECK(d != NULL);
  CHECK(d->ud_size == (1 + USB_SERIAL_STRING_SIZE) * sizeof(uint16_t));
  CHECK(d->ud_string[0] == d->ud_size);
  CHECK(d->ud_string[1] == USB_DESCRIPTOR_STRING);
  for (size_t i = 0; i < USB_SERIAL_STRING_SIZE; i++) {
    uint8_t lo = d->ud_string[2 + 2 * i];
    uint8_t hi = d->ud_string[2 + 2 * i + 1];
    CHECK(hi == 0);
    CHECK((lo >= '0' && lo <= '9') || (lo >= 'A' && lo <= 'V'));
    out[i] = (char)lo;
  }
  out[USB_SERIAL_STRING_SIZE] = '\0';
}

static void test_syn24_usb_serial_descriptor(void) {
  reset_host_state();
  // Fill entire spi_buffer with canary pattern and confirm getSerialStringDescriptor never writes to it
  uint8_t canary[sizeof(spi_buffer)];
  for (size_t i = 0; i < sizeof(canary); i++)
    canary[i] = (uint8_t)(0x5Au ^ (uint8_t)(i * 7u));
  memcpy(spi_buffer, canary, sizeof(spi_buffer));

  config._vna_mode = (1u << VNA_MODE_USB_UID);
  g_host_mcu_uid[0] = 0x12345678u;
  g_host_mcu_uid[1] = 0x9ABCDEF0u;
  g_host_mcu_uid[2] = 0x0FEDCBA9u;
  const USBDescriptor *d0 = get_descriptor(NULL, USB_DESCRIPTOR_STRING, STR_SERIAL, 0);
  char s0[USB_SERIAL_STRING_SIZE + 1];
  format_uid_str(s0, d0);
  CHECK(memcmp(spi_buffer, canary, sizeof(spi_buffer)) == 0);

  // Explicit old bug case 1: same (id0 + id2) with id1 == 0xFFFFFFFF previously collided
  char sa[USB_SERIAL_STRING_SIZE + 1], sb[USB_SERIAL_STRING_SIZE + 1];
  g_host_mcu_uid[0] = 0x11111111u; g_host_mcu_uid[1] = 0xFFFFFFFFu; g_host_mcu_uid[2] = 0x22222222u;
  format_uid_str(sa, getSerialStringDescriptor());
  g_host_mcu_uid[0] = 0x33333333u; g_host_mcu_uid[1] = 0xFFFFFFFFu; g_host_mcu_uid[2] = 0x00000000u;
  format_uid_str(sb, getSerialStringDescriptor());
  CHECK(strcmp(sa, sb) != 0);

  // Explicit old bug case 2: id1 == 0xFFFFFFFF masking low bits of id0 + id2 in OR mix
  g_host_mcu_uid[0] = 0x00000001u; g_host_mcu_uid[1] = 0xFFFFFFFFu; g_host_mcu_uid[2] = 0x00000000u;
  format_uid_str(sa, getSerialStringDescriptor());
  g_host_mcu_uid[0] = 0x00000002u; g_host_mcu_uid[1] = 0xFFFFFFFFu; g_host_mcu_uid[2] = 0x00000000u;
  format_uid_str(sb, getSerialStringDescriptor());
  CHECK(strcmp(sa, sb) != 0);

  // Single-bit flips across LSB/mid/MSB of every UID word id0, id1, id2 produce distinct serial strings
  const uint32_t bits[] = { 0x00000001u, 0x00010000u, 0x80000000u };
  g_host_mcu_uid[0] = 0x12345678u; g_host_mcu_uid[1] = 0x55AA55AAu; g_host_mcu_uid[2] = 0xDEADBEEFu;
  format_uid_str(s0, getSerialStringDescriptor());
  for (int w = 0; w < 3; w++) {
    for (size_t b = 0; b < ARRAY_COUNT(bits); b++) {
      uint32_t base[3] = { 0x12345678u, 0x55AA55AAu, 0xDEADBEEFu };
      base[w] ^= bits[b];
      memcpy(g_host_mcu_uid, base, sizeof(base));
      format_uid_str(sa, getSerialStringDescriptor());
      CHECK(strcmp(sa, s0) != 0);
    }
  }
  CHECK(memcmp(spi_buffer, canary, sizeof(spi_buffer)) == 0);
}

static void test_screenshot_rows(void) {
  uint8_t rgb[3];
  for (unsigned c = 0; c < 65536; ++c) {
    tiff_rgb888(c, rgb);
    CHECK(((rgb[0] >> 3) << 11 | (rgb[1] >> 2) << 5 | rgb[2] >> 3) == (int)c);
  }
  CHECK(rgb[0] == 255 && rgb[1] == 255 && rgb[2] == 255);
  char row[1440], packed[1500];
  const unsigned lengths[] = {0,1,2,3,127,128,129,320,480,960,1440};
  for (unsigned mode = 0; mode < 3; ++mode) {
    for (unsigned i = 0; i < sizeof(row); ++i)
      row[i] = mode == 0 ? 255 : mode == 1 ? i : i / (1 + (i % 5));
    for (unsigned j = 0; j < ARRAY_COUNT(lengths); ++j) {
      unsigned len = lengths[j], pos = 0, out = 0;
      unsigned end = packbits(row, packed, len);
      if (mode == 0 && len == 960) CHECK(end == 16);
      if (mode == 1 && len == 960) CHECK(end == 968);
      while (pos < end) {
        int tag = (int8_t)packed[pos++];
        CHECK(tag != -128);
        unsigned count = 1 + abs(tag);
        CHECK(out + count <= len && pos + (tag < 0 ? 1 : count) <= end);
        for (unsigned k = 0; k < count; ++k)
          CHECK(row[out++] == packed[pos + (tag < 0 ? 0 : k)]);
        pos += tag < 0 ? 1 : count;
      }
      CHECK(out == len);
    }
  }
}

static void test_menu_values(void) {
  reset_host_state();
  frequency1 = frequency0 + 31;
  var_freq = 4321;
  CHECK(get_sweep_frequency(ST_VAR) == 4321 && get_sweep_frequency(ST_STEP) == 1);
  CHECK(fabsf(sweep_step_hz() - 1.55f) < 1e-6f);
  sweep_points = 1;
  CHECK(!get_sweep_frequency(ST_STEP) && !sweep_step_hz());
  current_trace = 0;
  trace[0].type = TRC_LOGMAG;
  set_trace_scale(0, 10.0f);
  set_trace_refpos(0, 7.0f);
  button_t button = {0};
  input_scale(0, &button);
  CHECK(strstr(button.label, "10"));
  input_ref(0, &button);
  CHECK(strstr(button.label, "7"));
}

static void test_language(void) {
  reset_host_state();
  config._reserved[0] = 0;
  CHECK(!strcmp(menu_text(menu_top[0].label), "DISPLAY"));
  menu_config_cb(MENU_CONFIG_LANGUAGE);
  CHECK(CHINESE && !strcmp(menu_text(menu_top[0].label), Z_display));
  CHECK(!strcmp(menu_text(menu_sdcard[0].label), Z_load));
  CHECK(menu_calop[2].data == CAL_LOAD && !strcmp(menu_text(menu_calop[2].label), Z_loadstd));
  CHECK(menu_text(menu_measure[0].label) == menu_measure[0].label);
  CHECK(menu_text(menu_device[0].label) == menu_device[0].label);
  CHECK(config_save() == 0);
  menu_config_cb(MENU_CONFIG_LANGUAGE);
  CHECK(!CHINESE && config_recall() == 0 && CHINESE);
  glyph_count = 0;
  draw_zh_label(Z_display Z_expert, 0, 0, 24);
  CHECK(glyph_count == 6);
  menu_config_cb(MENU_CONFIG_LANGUAGE);
}

static void test_trace_and_sd_close(void) {
  reset_host_state();
  for (int t = 0; t < TRACES_MAX; ++t) trace[t].enabled = (t == 0 || t == 1);
  current_trace = 0;
  button_t button = {0};
  CHECK(menu_scale[0].reference == (const void *)menu_atrace_acb);
  menu_atrace_acb(0, &button);
  CHECK(strstr(button.label, "TRACE 0") != NULL);
  menu_atrace_acb(0, NULL);
  CHECK(current_trace == 1);
  menu_atrace_acb(0, &button);
  CHECK(strstr(button.label, "TRACE 1") != NULL);
  config._reserved[0] = 0x5a;
  menu_atrace_acb(0, &button);
  CHECK(button.label[0] == Z_tracen[0]);
  config._reserved[0] = 0;
  menu_atrace_acb(0, NULL);
  CHECK(current_trace == 0);
  g_close_res = FR_DISK_ERR;
  g_unmount_seen = false;
  CHECK(sd_close_file() == FR_DISK_ERR && g_unmount_seen);
  g_close_res = FR_OK;
  g_unmount_seen = false;
  CHECK(sd_close_file() == FR_OK && !g_unmount_seen);
}

static void test_sd_name_and_read_helpers(void) {
  char text[FF_LFN_BUF + 1];
  browser_format_name(text, sizeof(text), "abcdefghij", 8);
  CHECK(!strcmp(text, "ab...hij"));
  browser_format_name(text, sizeof(text), "ab\x80\xff" "cd", 8);
  CHECK(!strcmp(text, "ab??cd"));

  reset_host_state();
  g_sd_size = 1;
  g_sd_pos = 0;
  g_sd_buf[0] = 0x5a;
  uint8_t data[2] = {0};
  CHECK(sd_read_full(fs_file, data, sizeof(data)) == FR_DISK_ERR);
  g_sd_size = 2;
  g_sd_pos = 0;
  g_sd_buf[0] = 0x5a;
  g_sd_buf[1] = 0xa5;
  CHECK(sd_read_full(fs_file, data, sizeof(data)) == FR_OK);
  CHECK(data[0] == 0x5a && data[1] == 0xa5);
}

static void test_sd_read_frames(void) {
  char *args[] = {"data.bin", "checked"};
  for (int checked = 0; checked <= 1; ++checked) {
    reset_host_state();
    reset_shell_capture();
    shell_stream = (BaseSequentialStream *)&g_host_stream;
    g_sd_size = 1024;
    g_sd_pos = 0;
    g_sd_read_res = FR_OK;
    for (size_t i = 0; i < g_sd_size; ++i) g_sd_buf[i] = (uint8_t)i;
    FIL *file = fs_file;
    file->obj.objsize = g_sd_size;
    cmd_sd_read(checked ? 2 : 1, args);
    const uint8_t *out = (const uint8_t *)g_shell_out;
    if (checked) {
      size_t pos = 0;
      for (unsigned block = 0; block < 2; ++block) {
        CHECK(pos + 2 <= g_shell_out_len);
        unsigned len = out[pos] | ((unsigned)out[pos + 1] << 8);
        pos += 2;
        CHECK(len == 512 && pos + len <= g_shell_out_len);
        CHECK(!memcmp(out + pos, g_sd_buf + block * 512, 512));
        pos += len;
      }
      CHECK(pos + 2 == g_shell_out_len && out[pos] == 0 && out[pos + 1] == 0);
    } else {
      CHECK(g_shell_out_len == 4 + 1024);
      CHECK(out[0] == 0 && out[1] == 4 && out[2] == 0 && out[3] == 0);
      CHECK(!memcmp(out + 4, g_sd_buf, 1024));
    }
  }
  reset_host_state();
  reset_shell_capture();
  shell_stream = (BaseSequentialStream *)&g_host_stream;
  g_sd_size = 1024;
  g_sd_pos = 0;
  g_sd_read_res = FR_DISK_ERR;
  FIL *file = fs_file;
  file->obj.objsize = g_sd_size;
  cmd_sd_read(2, args);
  CHECK(g_shell_out_len == 2 && (uint8_t)g_shell_out[0] == 0xff && (uint8_t)g_shell_out[1] == 0xff);
}

int main(void) {
  test_sd_name_and_read_helpers();
  test_trace_and_sd_close();
  test_language();
  test_screenshot_rows();
  test_menu_values();
  test_syn23_script_draw_isolation();
  test_syn24_usb_serial_descriptor();
  test_sd_read_frames();
  printf("test_wi8_shared_buffers: all checks passed\n");
  return 0;
}
