// fft.c - FFT radix-2 iterativa (igual que en el Avance 1)
//
// 1) Se reordenan las muestras en orden "bit-reversal".
// 2) log2(N) etapas de mariposas: a' = a + W*b, b' = a - W*b, W = e^(-j*2*pi*k/len)
#include "fft.h"
#include <math.h>

void ventana_hann(float *x, int n) {
    for (int i = 0; i < n; i++) {
        float w = 0.5f * (1.0f - cosf(2.0f * (float)M_PI * i / (n - 1)));
        x[i] *= w;
    }
}

void fft_radix2(float *re, float *im, int n) {
    // ---- 1) bit-reversal ----
    for (int i = 1, j = 0; i < n; i++) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            float t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }
    // ---- 2) mariposas ----
    for (int len = 2; len <= n; len <<= 1) {
        int mitad = len >> 1;
        float ang = -2.0f * (float)M_PI / len;
        for (int k = 0; k < mitad; k++) {
            float wr = cosf(ang * k);
            float wi = sinf(ang * k);
            for (int i = k; i < n; i += len) {
                int j = i + mitad;
                float tr = wr * re[j] - wi * im[j];
                float ti = wr * im[j] + wi * re[j];
                re[j] = re[i] - tr;  im[j] = im[i] - ti;
                re[i] = re[i] + tr;  im[i] = im[i] + ti;
            }
        }
    }
}
