#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define __FPU_USED 0
#include "hal.h"
#include "../../vna_math.c"

// Two complex impulses have a closed-form DFT at every output bin.
int main(void) {
  const double tau = 6.2831853071795864769;
  for (int inverse = 0; inverse <= 1; inverse++) {
    float data[FFT_SIZE][2] = {{0}};
    data[10][0] = 1.0f;
    data[187][1] = 0.5f;
    fft(data, inverse);
    for (int k = 0; k < FFT_SIZE; k++) {
      double phase = (inverse ? tau : -tau) * k / FFT_SIZE;
      double re = cos(10 * phase) - 0.5 * sin(187 * phase);
      double im = sin(10 * phase) + 0.5 * cos(187 * phase);
      if (fabs(data[k][0] - re) > 2e-5 || fabs(data[k][1] - im) > 2e-5) {
        fprintf(stderr, "FFT mismatch at bin %d (inverse=%d)\n", k, inverse);
        return EXIT_FAILURE;
      }
    }
  }
  puts("test_fft: forward and inverse DFT checks passed");
  return EXIT_SUCCESS;
}
