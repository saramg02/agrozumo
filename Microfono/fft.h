// fft.h - FFT radix-2 propia para diagnostico (REQ-AUD-09)
#ifndef FFT_H
#define FFT_H

void ventana_hann(float *x, int n);
void fft_radix2(float *re, float *im, int n);   // n debe ser potencia de 2

#endif
