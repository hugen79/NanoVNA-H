/*
 * Copyright (c) 2019-2020, Dmitry (DiSlord) dislordlive@gmail.com
 * All rights reserved.
 *
 * This is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 3, or (at your option)
 * any later version.
 *
 * The software is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with GNU Radio; see the file COPYING.  If not, write to
 * the Free Software Foundation, Inc., 51 Franklin Street,
 * Boston, MA 02110-1301, USA.
 */

#define VNA_I2C                         I2C1
#define I2C_CR2_SADD_7BIT_SHIFT         1
#define I2C_CR2_NBYTES_SHIFT            16

void i2c_set_timings(uint32_t timings) {
  VNA_I2C->CR1&=~I2C_CR1_PE;
  VNA_I2C->TIMINGR = timings;
  VNA_I2C->CR1|= I2C_CR1_PE;
}

void i2c_start(void) {
  rccEnableI2C1(FALSE);
  i2c_set_timings(STM32_I2C_INIT_T);
}

// One deadline covers bus acquisition, all bytes, the repeated START and STOP.
static bool i2c_wait(uint32_t mask, uint32_t expected, systime_t start) {
  do {
    uint32_t status = VNA_I2C->ISR;
    // ES0223 §2.11.8 / ES0204 §2.5.7: BERR can be spurious in master
    // mode. It does not terminate the transaction or extend its deadline.
    if (status & I2C_ISR_BERR) VNA_I2C->ICR = I2C_ICR_BERRCF;
    if (status & (I2C_ISR_NACKF | I2C_ISR_ARLO | I2C_ISR_OVR)) break;
    if ((status & mask) == expected) return true;
  } while ((systime_t)(chVTGetSystemTimeX() - start) < MS2ST(20));
  // Disabling PE releases the master and resets its state. The next START
  // re-enables it; TIMINGR is retained while PE is clear.
  VNA_I2C->CR1 &= ~I2C_CR1_PE;
  // RM0091/RM0316 require at least three APB clocks with PE low.
  for (unsigned i = 0; i < 3; ++i) (void)VNA_I2C->CR1;
  return false;
}

static bool i2c_begin(systime_t start) {
  VNA_I2C->CR1 |= I2C_CR1_PE;
  VNA_I2C->ICR = I2C_ICR_STOPCF | I2C_ICR_NACKCF | I2C_ICR_BERRCF | I2C_ICR_ARLOCF | I2C_ICR_OVRCF;
  return i2c_wait(I2C_ISR_BUSY, 0, start);
}

static bool i2c_send(uint32_t request, const uint8_t *w, size_t wn, systime_t start) {
  VNA_I2C->CR2 = request | (wn << I2C_CR2_NBYTES_SHIFT);
  do {
    if (!i2c_wait(I2C_ISR_TXIS, I2C_ISR_TXIS, start)) return false;
    VNA_I2C->TXDR = *w++;
  } while (--wn);
  return true;
}

bool i2c_transfer(uint8_t addr, const uint8_t *w, size_t wn) {
  if (!wn || wn > 255) return false;
  systime_t start = chVTGetSystemTimeX();
  uint32_t request = (addr << I2C_CR2_SADD_7BIT_SHIFT) | I2C_CR2_START | I2C_CR2_AUTOEND;
  // The last TXDR write only stages a byte. A final-byte NACK must fail.
  return i2c_begin(start) && i2c_send(request, w, wn, start) && i2c_wait(I2C_ISR_STOPF, I2C_ISR_STOPF, start);
}

bool i2c_receive(uint8_t addr, const uint8_t *w, size_t wn, uint8_t *r, size_t rn) {
  if (!rn) return i2c_transfer(addr, w, wn);
  if (wn > 255 || rn > 255) return false;
  systime_t start = chVTGetSystemTimeX();
  if (!i2c_begin(start)) return false;
  uint32_t request = (addr << I2C_CR2_SADD_7BIT_SHIFT) | I2C_CR2_START;
  if (wn && (!i2c_send(request, w, wn, start) || !i2c_wait(I2C_ISR_TC, I2C_ISR_TC, start))) return false;
  VNA_I2C->CR2 = request | (rn << I2C_CR2_NBYTES_SHIFT) | I2C_CR2_RD_WRN | I2C_CR2_AUTOEND;
  do {
    if (!i2c_wait(I2C_ISR_RXNE, I2C_ISR_RXNE, start)) return false;
    *r++ = VNA_I2C->RXDR;
  } while (--rn);
  return i2c_wait(I2C_ISR_STOPF, I2C_ISR_STOPF, start);
}
