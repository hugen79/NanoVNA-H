// Exercise the same I2Cv2 master used by both STM32 targets.
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define I2C_CR1_PE       1u
#define I2C_CR2_RD_WRN   (1u << 10)
#define I2C_CR2_START    (1u << 13)
#define I2C_CR2_AUTOEND  (1u << 25)
#define I2C_ISR_TXIS     (1u << 1)
#define I2C_ISR_RXNE     (1u << 2)
#define I2C_ISR_NACKF    (1u << 4)
#define I2C_ISR_STOPF    (1u << 5)
#define I2C_ISR_TC       (1u << 6)
#define I2C_ISR_BERR     (1u << 8)
#define I2C_ISR_ARLO     (1u << 9)
#define I2C_ISR_OVR      (1u << 10)
#define I2C_ISR_BUSY     (1u << 15)
#define I2C_ICR_STOPCF I2C_ISR_STOPF
#define I2C_ICR_NACKCF I2C_ISR_NACKF
#define I2C_ICR_BERRCF I2C_ISR_BERR
#define I2C_ICR_ARLOCF I2C_ISR_ARLO
#define I2C_ICR_OVRCF I2C_ISR_OVR
#define STM32_I2C_INIT_T 0x1234u
#define rccEnableI2C1(x) ((void)0)
#define MS2ST(ms) (ms)
typedef uint32_t systime_t;
static systime_t ticks;
static unsigned polls;
static systime_t chVTGetSystemTimeX(void) {
  assert(++polls < 100); // all stall/error cases must return
  return ticks++;
}

typedef struct { uint32_t CR1, CR2, TIMINGR, ISR, ICR, TXDR, RXDR; } registers_t;
static registers_t regs;
static uint32_t held, fail_on, fault, starts[2];
static uint8_t sent[8];
static unsigned nstarts, nsent, left, berr_clears;
static bool receiving, active;

static registers_t *model(void) {
  if (regs.ICR) {
    if (regs.ICR == I2C_ICR_BERRCF) ++berr_clears;
    regs.ISR &= ~regs.ICR;
    regs.ICR = 0;
  }
  if (regs.CR2 & I2C_CR2_START) {
    assert(nstarts < 2);
    starts[nstarts++] = regs.CR2;
    left = (regs.CR2 >> 16) & 255;
    receiving = (regs.CR2 & I2C_CR2_RD_WRN) != 0;
    regs.CR2 &= ~I2C_CR2_START;
    regs.ISR = I2C_ISR_BUSY;
    active = true;
  }
  if (!active) return &regs;
  if (regs.TXDR != UINT32_MAX) {
    assert(left && nsent < sizeof(sent));
    sent[nsent++] = (uint8_t)regs.TXDR;
    regs.TXDR = UINT32_MAX;
    --left;
  } else if (regs.ISR & I2C_ISR_RXNE) {
    // The next access reads RXDR. A single register byte is used in these reads.
    assert(left == 1);
    --left;
  }
  uint32_t next = left ? (receiving ? I2C_ISR_RXNE : I2C_ISR_TXIS) :
                         ((regs.CR2 & I2C_CR2_AUTOEND) ? I2C_ISR_STOPF : I2C_ISR_TC);
  regs.ISR = (held == next ? 0 : next) | (next == fail_on ? fault : 0);
  if (next != I2C_ISR_STOPF || held == next) regs.ISR |= I2C_ISR_BUSY;
  return &regs;
}
#define I2C1 model()
#include "../../i2c_v2.c"

static void reset(void) {
  memset(&regs, 0, sizeof(regs));
  regs.TXDR = UINT32_MAX;
  regs.RXDR = 0x78;
  ticks = UINT32_MAX - 7;
  polls = nstarts = nsent = left = berr_clears = 0;
  active = false;
  held = fail_on = fault = 0;
  i2c_start();
}

int main(void) {
  const uint8_t w[] = {0x21, 0x67};
  uint8_t r;
  reset();
  assert(i2c_transfer(0x60, w, 2));
  assert(nstarts == 1 && nsent == 2 && !memcmp(sent, w, 2));
  assert(starts[0] == (0xc0 | (2u << 16) | I2C_CR2_AUTOEND | I2C_CR2_START));
  reset();
  assert(i2c_receive(0x18, w, 1, &r, 1));
  assert(r == 0x78 && nsent == 1 && nstarts == 2);
  assert(!(starts[0] & I2C_CR2_AUTOEND) && (starts[1] & I2C_CR2_RD_WRN));
  reset();
  assert(i2c_receive(0x18, NULL, 0, &r, 1) && r == 0x78 && nstarts == 1);
  assert(!i2c_transfer(0x18, NULL, 0) && !i2c_transfer(0x18, w, 256));

  const uint32_t phases[] = {I2C_ISR_BUSY, I2C_ISR_TXIS, I2C_ISR_TC, I2C_ISR_RXNE, I2C_ISR_STOPF};
  for (size_t i = 0; i < sizeof(phases) / sizeof(phases[0]); ++i) {
    reset();
    held = phases[i];
    if (held == I2C_ISR_BUSY) regs.ISR = I2C_ISR_BUSY;
    assert(!i2c_receive(0x18, w, 1, &r, 1));
    assert(polls == 21 && !(regs.CR1 & I2C_CR1_PE));
  }

  const uint32_t berr_phases[] = {I2C_ISR_TXIS, I2C_ISR_STOPF};
  for (size_t i = 0; i < sizeof(berr_phases) / sizeof(berr_phases[0]); ++i) {
    reset();
    fail_on = berr_phases[i];
    fault = I2C_ISR_BERR;
    assert(i2c_transfer(0x60, w, 2));
    assert(nsent == 2 && polls == 1);
    assert(berr_clears || regs.ICR == I2C_ICR_BERRCF);
  }
  reset();
  held = fail_on = I2C_ISR_TXIS;
  fault = I2C_ISR_BERR;
  assert(!i2c_transfer(0x60, w, 2) && polls == 21 && berr_clears);

  const uint32_t errors[] = {I2C_ISR_NACKF, I2C_ISR_ARLO, I2C_ISR_OVR, I2C_ISR_BERR | I2C_ISR_NACKF};
  for (size_t i = 0; i < sizeof(errors) / sizeof(errors[0]); ++i) {
    reset();
    fail_on = I2C_ISR_STOPF;
    fault = errors[i];
    assert(!i2c_transfer(0x60, w, 2) && nsent == 2);
    assert(polls == 1 && !(regs.CR1 & I2C_CR1_PE));
    active = false; // PE was cleared, simulating an idle device on the next attempt
    fail_on = fault = 0;
    assert(i2c_transfer(0x60, w, 2));
  }
  reset();
  fail_on = I2C_ISR_TC;
  fault = I2C_ISR_NACKF;
  assert(!i2c_receive(0x18, w, 1, &r, 1) && nstarts == 1);
  puts("test_i2c_v2: transfer, NACK, deadline, retry passed");
  return 0;
}
