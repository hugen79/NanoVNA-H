#ifndef HOST_STUB_HAL_H
#define HOST_STUB_HAL_H

#include "ch.h"
#include "halconf.h"

typedef struct {
  int dummy;
} USBConfig;

typedef struct {
  int state;
} USBDriver;

typedef struct {
  USBDriver *usbp;
} SerialUSBConfig;

typedef struct {
  int state;
  const SerialUSBConfig *config;
  int iqueue;
  int oqueue;
} SerialUSBDriver;

typedef struct {
  uint32_t speed;
  uint32_t cr1;
  uint32_t cr2;
  uint32_t cr3;
} SerialConfig;

#define BOARD_NAME "NanoVNA-H"
#define PORT_ARCHITECTURE_NAME "HOST"
#define PORT_CORE_VARIANT_NAME "HOST"
#define PLATFORM_NAME "HOST"
#define USART_CR2_STOP1_BITS 0

extern USBDriver USBD1;
extern SerialUSBDriver SD1;

typedef struct {
  uint32_t BSRR;
  uint32_t IDR;
} GPIO_TypeDef;

typedef struct {
  uint32_t CNT;
} TIM_TypeDef;

typedef struct {
  uint32_t CR;
  uint32_t TR;
  uint32_t DR;
  uint32_t BKP0R;
  uint32_t BKP1R;
  uint32_t BKP2R;
  uint32_t BKP3R;
  uint32_t BKP4R;
} RTC_TypeDef;

extern GPIO_TypeDef host_gpioc;
extern RTC_TypeDef host_rtc;
#define GPIOC (&host_gpioc)
#define GPIOC_LED 13
#define RTC (&host_rtc)
#define RTC_CR_COE 1u

#define ADC_CHSELR_CHSEL6 (1u << 6)
#define ADC_CHSELR_CHSEL7 (1u << 7)

#define I2C_TIMINGR_PRESC_Pos 28
#define I2C_TIMINGR_SCLDEL_Pos 20
#define I2C_TIMINGR_SDADEL_Pos 16
#define I2C_TIMINGR_SCLH_Pos 8
#define I2C_TIMINGR_SCLL_Pos 0

#define STM32_DMA_ISR_TCIF (1u << 1)
#define STM32_DMA_ISR_HTIF (1u << 2)
#define USB_ACTIVE 1

static inline void halInit(void) {}
static inline void boardInit(void) {}
static inline void sduObjectInit(SerialUSBDriver *sdup) { (void)sdup; }
static inline void sduStart(SerialUSBDriver *sdup, const SerialUSBConfig *cfg) { (void)sdup; (void)cfg; }
#ifdef HOST_CUSTOM_HAL_HOOKS
int usbGetDriverStateI(void *usbp);
void sduDisconnectI(SerialUSBDriver *sdup);
void sduConfigureHookI(SerialUSBDriver *sdup);
void qResetI(void *q);
#else
static inline int usbGetDriverStateI(void *usbp) { (void)usbp; return 0; }
static inline void sduDisconnectI(SerialUSBDriver *sdup) { (void)sdup; }
static inline void sduConfigureHookI(SerialUSBDriver *sdup) { (void)sdup; }
static inline void qResetI(void *q) { (void)q; }
#endif
static inline void usbDisconnectBus(void *usbp) { (void)usbp; }
static inline void usbStart(void *usbp, const USBConfig *cfg) { (void)usbp; (void)cfg; }
static inline void usbConnectBus(void *usbp) { (void)usbp; }
static inline size_t chnReadTimeout(void *chn, uint8_t *bp, size_t n, systime_t time) { (void)chn; (void)bp; (void)n; (void)time; return 0; }
static inline size_t chnWriteTimeout(void *chn, const uint8_t *bp, size_t n, systime_t time) { (void)chn; (void)bp; (void)n; (void)time; return n; }
#ifdef HOST_CUSTOM_STREAM_HOOKS
size_t streamWrite(void *s, const void *b, size_t n);
size_t streamRead(void *s, void *b, size_t n);
#else
static inline size_t streamWrite(void *s, const void *b, size_t n) { (void)s; (void)b; return n; }
static inline size_t streamRead(void *s, void *b, size_t n) { (void)s; (void)b; (void)n; return 0; }
#endif
static inline void NVIC_SystemReset(void) {}
static inline size_t sdWriteTimeout(void *s, const uint8_t *b, size_t n, systime_t t) { (void)s; (void)b; (void)t; return n; }
static inline size_t sdReadTimeout(void *s, uint8_t *b, size_t n, systime_t t) { (void)s; (void)b; (void)n; (void)t; return 0; }
static inline void sdSetBaudrate(void *s, uint32_t b) { (void)s; (void)b; }
static inline void sdStart(void *s, const SerialConfig *c) { (void)s; (void)c; }
static inline void rccEnableDMA1(bool lp) { (void)lp; }

#endif
