// filtros.c - Filtro FIR multibanda y banco IIR, calculados con formulas
// (sin designfilt, butter, fir1 ni librerias de filtrado)
//
// ---------------- FIR multibanda (REQ-AUD-04) ----------------
// Respuesta ideal de un pasa-banda de f1 a f2 (wc = 2*pi*f/Fs), centrada en M/2:
//   hd[n] = ( sin(wc2*(n - M/2)) - sin(wc1*(n - M/2)) ) / (pi*(n - M/2))
//   hd[M/2] = (wc2 - wc1) / pi
// Se suman (superponen) las dos bandas, 900 +- 75 Hz y 1200 +- 75 Hz,
// y se multiplica por la ventana Hamming:
//   w[n] = 0.54 - 0.46*cos(2*pi*n/M)        h[n] = hd[n]*w[n]
// Ecuacion en diferencias: y[n] = suma_k h[k]*x[n-k], k = 0..M
// Las muestras pasadas se guardan en un bufer circular (no se recorre memoria).
//
// ---------------- Banco IIR (REQ-AUD-05) ----------------
// Prototipo Butterworth pasa-bajas orden 1, Wc = 1 rad/s:  Ha(s) = 1/(s + 1)
// Pasa-bajas -> pasa-banda:  s -> (s^2 + W0^2)/(B*s)
//   H(s) = B*s / (s^2 + B*s + W0^2)
// Pre-warping de las orillas de la banda:  W = (2/Ts)*tan(w/2) = 2*Fs*tan(pi*f/Fs)
//   B = W2 - W1,  W0^2 = W1*W2
// Bilineal s = K*(1 - z^-1)/(1 + z^-1), K = 2*Fs:
//   b0 = B*K, b1 = 0, b2 = -B*K
//   a0 = K^2 + B*K + W0^2,  a1 = 2*(W0^2 - K^2),  a2 = K^2 - B*K + W0^2
//   (todo se divide entre a0)
// Un biquad por tono, los dos en paralelo: y = y_900 + y_1200
// Cada biquad en Forma Directa II:
//   w[n] = x[n] - a1*w[n-1] - a2*w[n-2]
//   y[n] = b0*w[n] + b1*w[n-1] + b2*w[n-2]
#include "filtros.h"
#include "config.h"
#include <stdio.h>
#include <math.h>

#define FIR_LEN (FIR_M + 1)

// ---- FIR ----
static float h[FIR_LEN];        // coeficientes
static float xbuf[FIR_LEN];     // bufer circular con las ultimas M+1 entradas
static int pos = 0;             // donde se escribe la muestra nueva

// ---- IIR ----
typedef struct {
    float b0, b1, b2, a1, a2;   // coeficientes (a0 = 1)
    float w1, w2;               // estados w[n-1], w[n-2]
    float r_polo;               // radio de los polos (para checar estabilidad)
} biquad_t;

static biquad_t bq[2];          // [0] = 900 Hz, [1] = 1200 Hz

static filtro_t activo = FILTRO_FIR;

// ------------------------------------------------------------------

static void fir_disenar(void) {
    const double fc[2] = { F_TONO_1, F_TONO_2 };
    for (int n = 0; n < FIR_LEN; n++) {
        double m = n - FIR_M / 2.0;
        double hd = 0.0;
        for (int b = 0; b < 2; b++) {
            double w1 = 2.0 * M_PI * (fc[b] - FIR_MEDIO_BW) / FS_HZ;
            double w2 = 2.0 * M_PI * (fc[b] + FIR_MEDIO_BW) / FS_HZ;
            if (m == 0.0) hd += (w2 - w1) / M_PI;
            else          hd += (sin(w2 * m) - sin(w1 * m)) / (M_PI * m);
        }
        double w = 0.54 - 0.46 * cos(2.0 * M_PI * n / FIR_M);   // Hamming
        h[n] = (float)(hd * w);
    }
}

static void biquad_disenar(biquad_t *q, double f0, double medio_bw) {
    double K  = 2.0 * FS_HZ;
    double W1 = K * tan(M_PI * (f0 - medio_bw) / FS_HZ);   // pre-warping
    double W2 = K * tan(M_PI * (f0 + medio_bw) / FS_HZ);
    double B  = W2 - W1;
    double W0sq = W1 * W2;

    double a0 = K * K + B * K + W0sq;
    q->b0 = (float)(B * K / a0);
    q->b1 = 0.0f;
    q->b2 = (float)(-B * K / a0);
    q->a1 = (float)(2.0 * (W0sq - K * K) / a0);
    q->a2 = (float)((K * K - B * K + W0sq) / a0);

    // polos de z^2 + a1*z + a2: si son complejos, |p| = sqrt(a2)
    double disc = (double)q->a1 * q->a1 - 4.0 * q->a2;
    if (disc < 0) {
        q->r_polo = (float)sqrt(q->a2);
    } else {
        double p1 = fabs((-q->a1 + sqrt(disc)) / 2.0);
        double p2 = fabs((-q->a1 - sqrt(disc)) / 2.0);
        q->r_polo = (float)(p1 > p2 ? p1 : p2);
    }
    q->w1 = q->w2 = 0.0f;
}

void filtros_init(void) {
    fir_disenar();
    biquad_disenar(&bq[0], F_TONO_1, IIR_MEDIO_BW);
    biquad_disenar(&bq[1], F_TONO_2, IIR_MEDIO_BW);
    filtro_reset();
}

void filtro_reset(void) {
    for (int i = 0; i < FIR_LEN; i++) xbuf[i] = 0.0f;
    pos = 0;
    for (int b = 0; b < 2; b++) bq[b].w1 = bq[b].w2 = 0.0f;
}

void filtro_elegir(filtro_t f) {
    activo = f;
    filtro_reset();
}

filtro_t filtro_actual(void) {
    return activo;
}

const char *filtro_nombre(filtro_t f) {
    if (f == FILTRO_FIR) return "FIR";
    if (f == FILTRO_IIR) return "IIR";
    return "NONE";
}

// ------------------------------------------------------------------

static float fir_muestra(float x) {
    xbuf[pos] = x;                  // la muestra nueva sustituye a la mas vieja
    float y = 0.0f;
    int i = pos;
    for (int k = 0; k < FIR_LEN; k++) {
        y += h[k] * xbuf[i];        // h[k] * x[n-k]
        i--;
        if (i < 0) i = FIR_LEN - 1; // el indice da la vuelta (bufer circular)
    }
    pos++;
    if (pos >= FIR_LEN) pos = 0;
    return y;
}

static float biquad_muestra(biquad_t *q, float x) {
    float w = x - q->a1 * q->w1 - q->a2 * q->w2;
    float y = q->b0 * w + q->b1 * q->w1 + q->b2 * q->w2;
    q->w2 = q->w1;
    q->w1 = w;
    return y;
}

float filtro_muestra(float x) {
    if (activo == FILTRO_FIR) return fir_muestra(x);
    if (activo == FILTRO_IIR) return biquad_muestra(&bq[0], x) + biquad_muestra(&bq[1], x);
    return x;
}

// ------------------------------------------------------------------

int filtro_macs(filtro_t f) {
    if (f == FILTRO_FIR) return FIR_LEN;     // M+1 multiplicaciones por muestra
    if (f == FILTRO_IIR) return 2 * 5;       // 5 por biquad (b0, b1, b2, a1, a2)
    return 0;
}

int filtro_memoria(filtro_t f) {
    if (f == FILTRO_FIR) return (int)(sizeof(h) + sizeof(xbuf));
    if (f == FILTRO_IIR) return (int)(2 * 7 * sizeof(float));  // 5 coef + 2 estados
    return 0;
}

void filtros_imprimir(void) {
    printf("FIR M=%d, Hamming, bands %.0f+-%.0f Hz and %.0f+-%.0f Hz, delay=%.2f ms\n",
           FIR_M, F_TONO_1, FIR_MEDIO_BW, F_TONO_2, FIR_MEDIO_BW,
           FIR_M * 1000.0 / (2.0 * FS_HZ));
    printf("FIR_COEF_BEGIN\n");
    for (int n = 0; n < FIR_LEN; n++) printf("%d,%.8f\n", n, (double)h[n]);
    printf("FIR_COEF_END\n");
    for (int b = 0; b < 2; b++) {
        printf("IIR %.0f Hz: b=[%.8f %.8f %.8f] a=[1 %.8f %.8f] |polo|=%.5f %s\n",
               b == 0 ? F_TONO_1 : F_TONO_2,
               (double)bq[b].b0, (double)bq[b].b1, (double)bq[b].b2,
               (double)bq[b].a1, (double)bq[b].a2, (double)bq[b].r_polo,
               bq[b].r_polo < 1.0f ? "STABLE" : "UNSTABLE");
    }
}
