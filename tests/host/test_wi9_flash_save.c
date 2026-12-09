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

#ifndef __IO
#define __IO volatile
#endif

typedef struct {
  uint32_t ACR;
  uint32_t KEYR;
  uint32_t OPTKEYR;
  uint32_t SR;
  uint32_t CR;
  uint32_t AR;
  uint32_t RESERVED;
  uint32_t OBR;
  uint32_t WRPR;
} HostFlashRegs;

#define FLASH_SR_BSY    (1U << 0)
#define FLASH_SR_PGERR  (1U << 2)
#define FLASH_SR_WRPERR (1U << 4)
#define FLASH_SR_EOP    (1U << 5)
#define FLASH_CR_PG     (1U << 0)
#define FLASH_CR_PER    (1U << 1)
#define FLASH_CR_STRT   (1U << 6)
#define FLASH_CR_LOCK   (1U << 7)
#define FLASH_KEY1      0x45670123U
#define FLASH_KEY2      0xCDEF89ABU
static struct {
  HostFlashRegs regs;
  uint32_t sim_sr;
  uint32_t sim_cr;
  uint32_t sim_ar;
  uint32_t prev_sr;
  uint32_t prev_cr;
  uint32_t prev_ar;
  uint32_t unlock_seq;
  uint32_t unlock_count;
  uint32_t unlock_key_writes;
  uint32_t lock_count;
  uint32_t sr_clear_writes;
  uint32_t erase_ops;
  uint32_t prog_ops;
  uint32_t wait_busy_polls;
  uint32_t sim_bsy_polls_per_op;
  uint32_t sim_bsy_remaining;
  uint32_t sim_sr_during_bsy;
  uint32_t sim_pending_sr;
  uint32_t fail_on_erase_op;
  uint32_t fail_erase_sr;
  uint32_t fail_on_prog_op;
  uint32_t fail_prog_sr;
  uint32_t corrupt_on_prog_op;
  volatile uint16_t *corrupt_ptr;
  bool     pg_active;
  bool     erase_done;
  bool     exited_wait_while_busy;
} g_flash_sim;

static uint8_t *host_flash_resolve_page(uint32_t ar);

static void host_flash_sync(void) {
  if (g_flash_sim.regs.KEYR != 0) {
    uint32_t key = g_flash_sim.regs.KEYR;
    g_flash_sim.regs.KEYR = 0;
    g_flash_sim.unlock_key_writes++;
    if (key == FLASH_KEY1 && g_flash_sim.unlock_seq == 0) {
      g_flash_sim.unlock_seq = 1;
    } else if (key == FLASH_KEY2 && g_flash_sim.unlock_seq == 1) {
      g_flash_sim.unlock_seq = 0;
      g_flash_sim.sim_cr &= ~FLASH_CR_LOCK;
      g_flash_sim.unlock_count++;
    } else {
      g_flash_sim.unlock_seq = 0;
    }
  }

  if (g_flash_sim.regs.AR != g_flash_sim.prev_ar) {
    g_flash_sim.sim_ar = g_flash_sim.regs.AR;
    g_flash_sim.prev_ar = g_flash_sim.sim_ar;
  }

  if (g_flash_sim.regs.SR != g_flash_sim.prev_sr) {
    uint32_t w = g_flash_sim.regs.SR;
    g_flash_sim.sim_sr &= ~(w & (FLASH_SR_PGERR | FLASH_SR_WRPERR | FLASH_SR_EOP));
    g_flash_sim.sr_clear_writes++;
  }

  if (g_flash_sim.regs.CR != g_flash_sim.prev_cr) {
    uint32_t cr_w = g_flash_sim.regs.CR;
    if (g_flash_sim.sim_bsy_remaining > 0)
      g_flash_sim.exited_wait_while_busy = true;
    if ((cr_w & FLASH_CR_LOCK) && !(g_flash_sim.sim_cr & FLASH_CR_LOCK)) {
      g_flash_sim.sim_cr |= FLASH_CR_LOCK;
      g_flash_sim.lock_count++;
    }
    g_flash_sim.sim_cr = (cr_w & ~FLASH_CR_LOCK) | (g_flash_sim.sim_cr & FLASH_CR_LOCK);
    if (!(g_flash_sim.sim_cr & FLASH_CR_PG))
      g_flash_sim.pg_active = false;
    if (!(g_flash_sim.sim_cr & FLASH_CR_STRT))
      g_flash_sim.erase_done = false;
  }

  if ((g_flash_sim.sim_cr & (FLASH_CR_PER | FLASH_CR_STRT)) == (FLASH_CR_PER | FLASH_CR_STRT) &&
      !g_flash_sim.erase_done) {
    g_flash_sim.erase_done = true;
    g_flash_sim.erase_ops++;
    g_flash_sim.sim_cr &= ~FLASH_CR_STRT;
    if (g_flash_sim.sim_cr & FLASH_CR_LOCK) {
      g_flash_sim.sim_pending_sr = FLASH_SR_WRPERR;
    } else if (g_flash_sim.fail_on_erase_op == g_flash_sim.erase_ops) {
      g_flash_sim.sim_pending_sr = g_flash_sim.fail_erase_sr;
    } else {
      uint8_t *page = host_flash_resolve_page(g_flash_sim.sim_ar);
      CHECK(page != NULL);
      memset(page, 0xFF, 0x800U);
      g_flash_sim.sim_pending_sr = FLASH_SR_EOP;
    }
    g_flash_sim.sim_bsy_remaining = g_flash_sim.sim_bsy_polls_per_op;
  }
  if ((g_flash_sim.sim_cr & FLASH_CR_PG) && !g_flash_sim.pg_active) {
    g_flash_sim.pg_active = true;
    g_flash_sim.prog_ops++;
    if (g_flash_sim.corrupt_on_prog_op == g_flash_sim.prog_ops && g_flash_sim.corrupt_ptr)
      *g_flash_sim.corrupt_ptr ^= 0x0001u;
    if (g_flash_sim.sim_cr & FLASH_CR_LOCK)
      g_flash_sim.sim_pending_sr = FLASH_SR_WRPERR;
    else if (g_flash_sim.fail_on_prog_op == g_flash_sim.prog_ops)
      g_flash_sim.sim_pending_sr = g_flash_sim.fail_prog_sr;
    else
      g_flash_sim.sim_pending_sr = FLASH_SR_EOP;
    g_flash_sim.sim_bsy_remaining = g_flash_sim.sim_bsy_polls_per_op;
  }

  if (g_flash_sim.sim_bsy_remaining > 0) {
    g_flash_sim.sim_bsy_remaining--;
    g_flash_sim.wait_busy_polls++;
    g_flash_sim.sim_sr = (g_flash_sim.sim_sr & ~FLASH_SR_BSY) | FLASH_SR_BSY |
                         g_flash_sim.sim_sr_during_bsy;
  } else {
    g_flash_sim.sim_sr = (g_flash_sim.sim_sr & ~FLASH_SR_BSY) | g_flash_sim.sim_pending_sr;
    g_flash_sim.sim_pending_sr = 0;
  }

  g_flash_sim.regs.SR = g_flash_sim.sim_sr;
  g_flash_sim.prev_sr = g_flash_sim.sim_sr;
  g_flash_sim.regs.CR = g_flash_sim.sim_cr;
  g_flash_sim.prev_cr = g_flash_sim.sim_cr;
  g_flash_sim.regs.AR = g_flash_sim.sim_ar;
  g_flash_sim.prev_ar = g_flash_sim.sim_ar;
}

static HostFlashRegs *host_flash_step(void) {
  host_flash_sync();
  return &g_flash_sim.regs;
}

static void host_flash_reset_sim(bool locked) {
  memset(&g_flash_sim, 0, sizeof(g_flash_sim));
  if (locked)
    g_flash_sim.sim_cr = FLASH_CR_LOCK;
  g_flash_sim.regs.CR = g_flash_sim.sim_cr;
  g_flash_sim.prev_cr = g_flash_sim.sim_cr;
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

static _Alignas(4) uint8_t g_host_flash_area[SAVE_FULL_AREA_SIZE];
static _Alignas(4) uint8_t g_host_raw_pages[4 * FLASH_PAGESIZE];

static uint8_t *host_flash_resolve_page(uint32_t ar) {
  struct {
    uint8_t *base;
    size_t len;
  } regions[] = {
    { g_host_flash_area, sizeof(g_host_flash_area) },
    { g_host_raw_pages, sizeof(g_host_raw_pages) },
  };
  for (size_t i = 0; i < sizeof(regions) / sizeof(regions[0]); i++) {
    uint32_t start = (uint32_t)(uintptr_t)regions[i].base;
    uint64_t end = (uint64_t)start + (uint64_t)regions[i].len;
    if (ar >= start && (uint64_t)ar + FLASH_PAGESIZE <= end)
      return regions[i].base + (ar - start);
  }
  return NULL;
}
#define FLASH (host_flash_step())
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpointer-to-int-cast"
#include "../../NANOVNA_STM32_F072/flash.c"
#pragma GCC diagnostic pop
#undef FLASH

#undef SAVE_CONFIG_ADDR
#undef SAVE_PROP_CONFIG_ADDR
#define SAVE_PROP_CONFIG_ADDR ((uintptr_t)g_host_flash_area)
#define SAVE_CONFIG_ADDR      ((uintptr_t)(g_host_flash_area + SAVE_FULL_AREA_SIZE - SAVE_CONFIG_SIZE))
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

static char g_shell_out[4096];
static size_t g_shell_out_len = 0;
static msg_t host_stream_put(void *ip, uint8_t b) {
  (void)ip;
  if (g_shell_out_len + 1 < sizeof(g_shell_out)) {
    g_shell_out[g_shell_out_len++] = (char)b;
    g_shell_out[g_shell_out_len] = '\0';
  }
  return MSG_OK;
}
static size_t host_stream_write(void *ip, const uint8_t *bp, size_t n) {
  for (size_t i = 0; i < n; i++)
    host_stream_put(ip, bp[i]);
  return n;
}
static const HostStreamVMT g_host_stream_vmt = { host_stream_write, NULL, host_stream_put, NULL };
static HostStream g_host_stream = { &g_host_stream_vmt };

static int g_lcd_printf_calls = 0;
static char g_msgbox_hdr[128];
static char g_msgbox_txt[128];

static void reset_lcd_capture(void) {
  g_lcd_printf_calls = 0;
  g_msgbox_hdr[0] = '\0';
  g_msgbox_txt[0] = '\0';
}

int lcd_printf(int x, int y, const char *fmt, ...) {
  (void)x; (void)y;
  g_lcd_printf_calls++;
  if (strcmp(fmt, "%s") == 0) {
    va_list ap;
    va_start(ap, fmt);
    const char *s = va_arg(ap, const char *);
    if (g_msgbox_hdr[0] == '\0')
      snprintf(g_msgbox_hdr, sizeof(g_msgbox_hdr), "%s", s ? s : "(null)");
    else
      snprintf(g_msgbox_txt, sizeof(g_msgbox_txt), "%s", s ? s : "(null)");
    va_end(ap);
    return s ? (int)strlen(s) : 6;
  }
  return 0;
}
int lcd_printfV(int x, int y, const char *fmt, ...) { (void)x; (void)y; (void)fmt; return 0; }
void lcd_fill(int x, int y, int w, int h) { (void)x; (void)y; (void)w; (void)h; }
void lcd_bulk(int x, int y, int w, int h) { (void)x; (void)y; (void)w; (void)h; }
void lcd_read_memory(int x, int y, int w, int h, uint16_t *out) { (void)x; (void)y; (void)w; (void)h; (void)out; }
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
#ifndef lcd_set_font
void lcd_set_font(int type) { (void)type; }
#endif
void lcd_set_flip(bool f) { (void)f; }
void lcd_drawstring_size(const char *s, int x, int y, uint8_t sz) { (void)s; (void)x; (void)y; (void)sz; }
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
void host_wfi_hook(void) { wait_count = 0; }

static void reset_shell(void) {
  shell_stream = (BaseSequentialStream *)&g_host_stream;
  g_shell_out_len = 0;
  g_shell_out[0] = '\0';
}

static void reset_all(bool flash_locked) {
  memset(g_host_flash_area, 0xFF, sizeof(g_host_flash_area));
  memset(g_host_raw_pages, 0xFF, sizeof(g_host_raw_pages));
  host_flash_reset_sim(flash_locked);
  checksum_ok = 0;
  lastsaveid = NO_SAVE_SLOT;
  load_default_properties();
  config.magic = CONFIG_MAGIC;
  config._harmonic_freq_threshold = FREQUENCY_THRESHOLD;
  reset_shell();
  reset_lcd_capture();
  ui_mode = UI_NORMAL;
}
static void test_wait_loops_with_eop_and_bsy(void) {
  reset_all(true);
  g_flash_sim.sim_bsy_remaining = 5;
  g_flash_sim.sim_sr_during_bsy = FLASH_SR_EOP;
  g_flash_sim.sim_pending_sr = FLASH_SR_EOP;
  uint32_t wsr = flash_wait_for_last_operation();
  CHECK((wsr & FLASH_SR_BSY) == 0);
  CHECK((wsr & FLASH_SR_EOP) != 0);
  CHECK(g_flash_sim.wait_busy_polls == 5);

  reset_all(true);
  g_flash_sim.sim_bsy_polls_per_op = 6;
  g_flash_sim.sim_sr_during_bsy = FLASH_SR_EOP;
  uint16_t src[4] = { 0x1111u, 0x2222u, 0x3333u, 0x4444u };
  CHECK(flash_program_half_word_buffer((uint16_t *)g_host_raw_pages, src, sizeof(src)) == 0);
  host_flash_sync();
  CHECK(!g_flash_sim.exited_wait_while_busy);
  CHECK(g_flash_sim.wait_busy_polls == 30);
  CHECK((g_flash_sim.sim_sr & FLASH_SR_BSY) == 0);
  CHECK((g_flash_sim.sim_cr & FLASH_CR_LOCK) != 0);
  CHECK(memcmp(g_host_raw_pages, src, sizeof(src)) == 0);
}

static void test_unlock_skip_and_relock(void) {
  reset_all(false);
  CHECK(flash_erase_pages((uint32_t)(uintptr_t)g_host_raw_pages, FLASH_PAGESIZE) == 0);
  host_flash_sync();
  CHECK(g_flash_sim.unlock_key_writes == 0);
  CHECK((g_flash_sim.sim_cr & FLASH_CR_LOCK) != 0);

  reset_all(true);
  uint16_t src[2] = { 0xABCDu, 0x1234u };
  CHECK(flash_program_half_word_buffer((uint16_t *)g_host_raw_pages, src, sizeof(src)) == 0);
  host_flash_sync();
  CHECK(g_flash_sim.unlock_count == 1);
  CHECK(g_flash_sim.lock_count >= 1);
  CHECK((g_flash_sim.sim_cr & FLASH_CR_LOCK) != 0);
}

static void test_erase_and_program_errors(void) {
  reset_all(true);
  g_flash_sim.sim_sr = FLASH_SR_PGERR | FLASH_SR_EOP;
  g_flash_sim.regs.SR = g_flash_sim.sim_sr;
  g_flash_sim.prev_sr = g_flash_sim.sim_sr;
  CHECK(flash_erase_pages((uint32_t)(uintptr_t)g_host_raw_pages, FLASH_PAGESIZE) == 0);
  host_flash_sync();
  CHECK((g_flash_sim.sim_sr & (FLASH_SR_PGERR | FLASH_SR_WRPERR | FLASH_SR_EOP)) == 0);

  reset_all(true);
  g_flash_sim.fail_on_erase_op = 1;
  g_flash_sim.fail_erase_sr = FLASH_SR_WRPERR | FLASH_SR_EOP;
  CHECK(flash_erase_pages((uint32_t)(uintptr_t)g_host_raw_pages, FLASH_PAGESIZE) != 0);
  host_flash_sync();
  CHECK((g_flash_sim.sim_cr & FLASH_CR_LOCK) != 0);
  CHECK((g_flash_sim.sim_cr & FLASH_CR_PER) == 0);
  CHECK((g_flash_sim.sim_sr & (FLASH_SR_PGERR | FLASH_SR_WRPERR | FLASH_SR_EOP)) == 0);

  reset_all(true);
  uint16_t src[4] = { 1, 2, 3, 4 };
  g_flash_sim.fail_on_prog_op = 2;
  g_flash_sim.fail_prog_sr = FLASH_SR_PGERR | FLASH_SR_EOP;
  CHECK(flash_program_half_word_buffer((uint16_t *)g_host_raw_pages, src, sizeof(src)) != 0);
  host_flash_sync();
  CHECK(g_flash_sim.prog_ops == 2);
  CHECK((g_flash_sim.sim_cr & FLASH_CR_LOCK) != 0);
  CHECK((g_flash_sim.sim_cr & FLASH_CR_PG) == 0);
  CHECK((g_flash_sim.sim_sr & (FLASH_SR_PGERR | FLASH_SR_WRPERR | FLASH_SR_EOP)) == 0);
}
static void test_caldata_and_config_save_and_readback_corruption(void) {
  reset_all(true);
  CHECK(config_save() == 0);
  CHECK(caldata_save(1) == 0);
  CHECK(lastsaveid == 1);
  CHECK(get_properties(1) != NULL);
  CHECK((checksum_ok & (1U << 1)) != 0);

  /* Repeated save to same slot succeeds cleanly. */
  current_props._frequency0 = 5000000u;
  CHECK(caldata_save(1) == 0);
  CHECK(get_properties(1) != NULL);
  CHECK(get_properties(1)->_frequency0 == 5000000u);

  /* Silent read-back bit flip in slot 1 payload (past magic/checksum words). */
  uint16_t *slot1 = (uint16_t *)(g_host_flash_area + 1 * SAVE_PROP_CONFIG_SIZE);
  g_flash_sim.prog_ops = 0;
  g_flash_sim.corrupt_on_prog_op = sizeof(properties_t) / sizeof(uint16_t);
  g_flash_sim.corrupt_ptr = &slot1[4];
  CHECK(caldata_save(1) == -1);
  CHECK((checksum_ok & (1U << 1)) == 0);
  CHECK(get_properties(1) == NULL);
  CHECK(lastsaveid == NO_SAVE_SLOT);

  /* Silent read-back bit flip in config_save(). */
  reset_all(true);
  uint16_t *cfg_flash = (uint16_t *)(g_host_flash_area + SAVE_FULL_AREA_SIZE - SAVE_CONFIG_SIZE);
  g_flash_sim.corrupt_on_prog_op = sizeof(config_t) / sizeof(uint16_t);
  g_flash_sim.corrupt_ptr = &cfg_flash[2];
  CHECK(config_save() == -1);
}

static void test_ram_mutation_during_flash_program_fails(void) {
  /* Mutate RAM payload during first half-word write after checksum computation:
     flash matches RAM (memcmp passes), but stored flash checksum is invalid. */
  reset_all(true);
  CHECK(caldata_save(1) == 0);
  CHECK(lastsaveid == 1);
  CHECK((checksum_ok & (1U << 1)) != 0);

  g_flash_sim.prog_ops = 0;
  g_flash_sim.corrupt_on_prog_op = 1;
  g_flash_sim.corrupt_ptr = (volatile uint16_t *)&current_props._markers[0].index;
  CHECK(caldata_save(1) == -1);
  CHECK((checksum_ok & (1U << 1)) == 0);
  CHECK(get_properties(1) == NULL);
  CHECK(lastsaveid == NO_SAVE_SLOT);

  reset_all(true);
  g_flash_sim.corrupt_on_prog_op = 1;
  g_flash_sim.corrupt_ptr = (volatile uint16_t *)&config._vbat_offset;
  CHECK(config_save() == -1);
}

static void test_checksum_ok_invalidation_on_failure(void) {
  reset_all(true);
  CHECK(caldata_save(2) == 0);
  CHECK(get_properties(2) != NULL);
  CHECK(lastsaveid == 2);

  /* Prime cached properties in RAM, then fail subsequent flash write. */
  g_flash_sim.prog_ops = 0;
  g_flash_sim.fail_on_prog_op = 3;
  g_flash_sim.fail_prog_sr = FLASH_SR_PGERR | FLASH_SR_EOP;
  CHECK(caldata_save(2) == -1);
  CHECK((checksum_ok & (1U << 2)) == 0);
  CHECK(get_properties(2) == NULL);
  CHECK(lastsaveid == NO_SAVE_SLOT);
}
static void test_callers_report_save_failures(void) {
  char *slot0_argv[] = { "0" };
  char *key_argv[] = { "1234" };

  reset_all(true);
  cmd_saveconfig(0, NULL);
  CHECK(strstr(g_shell_out, "Config saved") != NULL);

  reset_all(true);
  g_flash_sim.fail_on_erase_op = 1;
  g_flash_sim.fail_erase_sr = FLASH_SR_WRPERR | FLASH_SR_EOP;
  cmd_saveconfig(0, NULL);
  CHECK(strstr(g_shell_out, "Save failed") != NULL);

  reset_all(true);
  cmd_save(1, slot0_argv);
  CHECK(g_shell_out[0] == '\0');

  reset_all(true);
  g_flash_sim.fail_on_prog_op = 2;
  g_flash_sim.fail_prog_sr = FLASH_SR_PGERR | FLASH_SR_EOP;
  cmd_save(1, slot0_argv);
  CHECK(strstr(g_shell_out, "Save failed") != NULL);

  reset_all(true);
  g_flash_sim.fail_on_erase_op = 1;
  g_flash_sim.fail_erase_sr = FLASH_SR_WRPERR | FLASH_SR_EOP;
  cmd_clearconfig(1, key_argv);
  CHECK(strstr(g_shell_out, "Clear failed") != NULL);

  reset_all(true);
  cmd_clearconfig(1, key_argv);
  CHECK(strstr(g_shell_out, "Config and all cal data cleared.") != NULL);

  reset_all(true);
  g_flash_sim.fail_on_erase_op = 1;
  g_flash_sim.fail_erase_sr = FLASH_SR_PGERR | FLASH_SR_EOP;
  menu_config_cb(MENU_CONFIG_SAVE);
  CHECK(strcmp(g_msgbox_hdr, "Error") == 0);
  CHECK(strcmp(g_msgbox_txt, "Save failed") == 0);

  reset_all(true);
  g_flash_sim.fail_on_prog_op = 2;
  g_flash_sim.fail_prog_sr = FLASH_SR_PGERR | FLASH_SR_EOP;
  menu_save_acb(0, NULL);
  CHECK(strcmp(g_msgbox_hdr, "Error") == 0);
  CHECK(strcmp(g_msgbox_txt, "Save failed") == 0);

  reset_all(true);
  menu_config_cb(MENU_CONFIG_SAVE);
  CHECK(g_msgbox_hdr[0] == '\0');
  menu_save_acb(0, NULL);
  CHECK(g_msgbox_hdr[0] == '\0');
}

static void test_slot_usage(void) {
  char expected[40];
  char past_last[4];
  snprintf(past_last, sizeof(past_last), "%d", SAVEAREA_MAX);
  char *bad[] = {past_last, "bad", "2junk", "4294967296", "0x", "-1", "0b2", ""};
  reset_all(true);
  for (unsigned recall = 0; recall < 2; recall++) {
    vna_shellcmd_t cmd = recall ? cmd_recall : cmd_save;
    snprintf(expected, sizeof(expected), "usage: %s 0..%d\r\n", recall ? "recall" : "save", SAVEAREA_MAX - 1);
    for (unsigned i = 0; i < ARRAY_COUNT(bad); i++) {
      reset_shell();
      cmd(1, &bad[i]);
      CHECK(strcmp(g_shell_out, expected) == 0);
    }
    reset_shell();
    cmd(0, NULL);
    CHECK(strcmp(g_shell_out, expected) == 0);
    reset_shell();
    cmd(2, bad);
    CHECK(strcmp(g_shell_out, expected) == 0);
  }
  CHECK(g_flash_sim.erase_ops == 0);
  CHECK(lastsaveid == NO_SAVE_SLOT);
  char last[4];
  snprintf(last, sizeof(last), "%d", SAVEAREA_MAX - 1);
  char *valid[] = {last, "+0b010", "0o003", "0x04"};
  const int slots[] = {SAVEAREA_MAX - 1, 2, 3, 4};
  for (unsigned i = 0; i < ARRAY_COUNT(valid); i++) {
    reset_shell();
    cmd_save(1, &valid[i]);
    CHECK(lastsaveid == slots[i] && g_shell_out[0] == '\0');
    lastsaveid = NO_SAVE_SLOT;
    cmd_recall(1, &valid[i]);
    CHECK(lastsaveid == slots[i] && g_shell_out[0] == '\0');
  }
}

int main(void) {
  test_slot_usage();
  test_wait_loops_with_eop_and_bsy();
  test_unlock_skip_and_relock();
  test_erase_and_program_errors();
  test_caldata_and_config_save_and_readback_corruption();
  test_ram_mutation_during_flash_program_fails();
  test_checksum_ok_invalidation_on_failure();
  test_callers_report_save_failures();
  printf("test_wi9_flash_save: PASS\n");
  return 0;
}
