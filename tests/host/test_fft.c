#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define __FPU_USED 0
#include "hal.h"
#include "../../vna_math.c"

// Two complex impulses have a closed-form DFT at every output bin.
int main(void) {
  const double tau = 6.2831853071795864769;
  for (unsigned i = 0; i < FFT_SIZE; ++i) {
    unsigned reversed = 0;
    for (unsigned bit = 0; bit < FFT_N; ++bit)
      reversed = (reversed << 1) | ((i >> bit) & 1U);
    if (reverse_bits(i, FFT_N) != reversed) {
      fprintf(stderr, "Bit reversal mismatch at %u\n", i);
      return EXIT_FAILURE;
    }
  }
  for (int inverse = 0; inverse <= 1; inverse++) {
    float data[FFT_SIZE][2] = {{0}};
    data[10][0] = 1.0f;
    data[187][1] = 0.5f;
    fft(data, inverse);
    for (int k = 0; k < FFT_SIZE; k++) {
      double phase = (inverse ? tau : -tau) * k / FFT_SIZE;
      double re = cos(10 * phase) - 0.5 * sin(187 * phase);
      double im = sin(10 * phase) + 0.5 * cos(187 * phase);
      if (!(fabs(data[k][0] - re) <= 2e-5 && fabs(data[k][1] - im) <= 2e-5)) {
        fprintf(stderr, "FFT mismatch at bin %d (inverse=%d)\n", k, inverse);
        return EXIT_FAILURE;
      }
    }
  }
  const float zeros[2] = {0.0f, -0.0f};
  for (int yi = 0; yi < 2; ++yi)
    for (int xi = 0; xi < 2; ++xi) {
      if (vna_atan2f(zeros[yi], zeros[xi]) != 0.0f ||
          vna_atan2f_deg(zeros[yi], zeros[xi]) != 0.0f) {
        fprintf(stderr, "Signed-zero atan2 check failed\n");
        return EXIT_FAILURE;
      }
    }
  puts("test_fft: forward and inverse DFT checks passed");
  return EXIT_SUCCESS;
}
