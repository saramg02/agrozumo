// goertzel.h - Energia de un solo bin de la DFT (REQ-AUD-07)
#ifndef GOERTZEL_H
#define GOERTZEL_H

typedef struct {
    double f_hz;
    double coef;    // 2*cos(2*pi*f/Fs)
} goertzel_t;

void   goertzel_init(goertzel_t *g, double f_hz, double fs_hz);
double goertzel_potencia(const goertzel_t *g, const double *x, int n);  // |X(k)|^2
double goertzel_amplitud(const goertzel_t *g, const double *x, int n);  // (2/N)*|X(k)|

#endif
