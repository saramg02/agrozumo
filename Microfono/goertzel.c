// goertzel.c - Goertzel (igual que en el Avance 1)
//
//   s[n] = x[n] + coef*s[n-1] - s[n-2],   coef = 2*cos(2*pi*f/Fs)
//   |X|^2 = s[N]^2 + s[N-1]^2 - coef*s[N]*s[N-1]
#include "goertzel.h"
#include <math.h>

void goertzel_init(goertzel_t *g, double f_hz, double fs_hz) {
    g->f_hz = f_hz;
    g->coef = 2.0 * cos(2.0 * M_PI * f_hz / fs_hz);
}

double goertzel_potencia(const goertzel_t *g, const double *x, int n) {
    double v1 = 0.0, v2 = 0.0;          // s[n-1], s[n-2], empiezan en 0
    for (int i = 0; i < n; i++) {
        double v0 = g->coef * v1 - v2 + x[i];
        v2 = v1;
        v1 = v0;
    }
    // paso extra con x[N] = 0
    double vN = g->coef * v1 - v2;
    double vN_1 = v1;
    return vN * vN + vN_1 * vN_1 - g->coef * vN * vN_1;
}

double goertzel_amplitud(const goertzel_t *g, const double *x, int n) {
    double p = goertzel_potencia(g, x, n);
    if (p < 0) p = 0;                   // por redondeo
    return (2.0 / n) * sqrt(p);
}
