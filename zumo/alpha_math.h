#ifndef ALPHA_MATH_H
#define ALPHA_MATH_H

#include <math.h>
#include <stdbool.h>

#define NSENS 5

// interpola la tabla de un sensor: lectura cruda -> radio en mm
// false si la lectura queda fuera de lo calibrado
static inline bool radio_desde_crudo(const float *radios, const float *crudos, int n,
                                     float lectura, float *radio) {
    for (int k = 0; k < n - 1; k++) {
        float a = crudos[k], b = crudos[k + 1];
        if (a == b) continue;
        if ((lectura >= a && lectura <= b) || (lectura <= a && lectura >= b)) {
            float t = (lectura - a) / (b - a);
            *radio = radios[k] + t * (radios[k + 1] - radios[k]);
            return true;
        }
    }
    return false;
}

// s = posicion de cada sensor sobre la barra (mm, centro = 0, + hacia S5)
// r = distancia de cada sensor a la esquina blanca (mm)
//
// ri^2 = r3^2 + si^2 + 2*r3*si*sin(alpha)
// o sea yi = ri^2 - si^2 es una recta a + b*si, se ajusta con minimos cuadrados
static inline bool alpha_calcular(const float s[NSENS], const float r[NSENS],
                                  float *alpha_deg, float *r_centro) {
    float ss = 0, ss2 = 0, sy = 0, ssy = 0;
    for (int i = 0; i < NSENS; i++) {
        float y = r[i] * r[i] - s[i] * s[i];
        ss  += s[i];
        ss2 += s[i] * s[i];
        sy  += y;
        ssy += s[i] * y;
    }
    float det = NSENS * ss2 - ss * ss;
    if (det <= 0.0f) return false;

    float a = (sy * ss2 - ss * ssy) / det;
    float b = (NSENS * ssy - ss * sy) / det;
    if (a <= 0.0f) return false;

    float r3 = sqrtf(a);
    float seno = b / (2.0f * r3);
    if (seno > 1.0f)  seno = 1.0f;
    if (seno < -1.0f) seno = -1.0f;

    *alpha_deg = asinf(seno) * 57.29578f;
    *r_centro = r3;
    return true;
}

#endif
