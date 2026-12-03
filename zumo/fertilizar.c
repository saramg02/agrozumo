// fertilizar.c - Campo B: el tractor recorre el gris en pasadas paralelas y
// aplica una dosis simulada segun la zona (mapa de prescripcion).
//
// Mapa de prescripcion: el tono del tapete depende de la distancia r a la
// esquina blanca, entonces la zona sale de r:
//   r < ZONA_R1  -> BAJA  (claro)   -> DOSIS_BAJA
//   r < ZONA_R2  -> MEDIA (gris)    -> DOSIS_MEDIA
//   si no        -> ALTA  (oscuro)  -> DOSIS_ALTA
// Modo FIJO: aplica DOSIS_FIJA en todos lados (como se hace sin mapa).
//
// Mapa de cobertura: el campo se divide en cuadritos de CELDA_MM. Cada 0.1 s se
// marcan los cuadritos que tapa el aplicador (centro y las dos orillas). De cada
// cuadrito se guarda cuantas veces se paso y la dosis promedio que recibio.
// Al final se compara contra la dosis objetivo del cuadrito.
#include "fertilizar.h"
#include "mision.h"
#include "config.h"
#include <stdio.h>
#include <math.h>
#include <string.h>

#define MAX_CELDAS_LADO 24

typedef struct
{
    float suma_dosis;
    unsigned short muestras;
    unsigned char visitas;
} celda_t;

static celda_t celdas[MAX_CELDAS_LADO][MAX_CELDAS_LADO];
static int nx = 0, ny = 0;
static float area_x0, area_y0;  // esquina (x minima, y minima) del area de trabajo
static int prev[3], n_prev = 0; // cuadritos marcados en el paso anterior

static modo_dosis_t modo = MODO_VARIABLE;
static float gramos = 0.0f;          // fertilizante simulado aplicado
static float gramos_objetivo = 0.0f; // lo que se habria aplicado con la dosis objetivo
static float dist_mm = 0.0f;

// limites de las pasadas (se calculan en fert_armar_pasadas)
static float px_primera, px_ultima, py_baja, py_alta;

// ------------------------------------------------------------------

zona_t fert_zona(float x, float y)
{
    float r = hypotf(x - ESQ_BLANCA_X, y - ESQ_BLANCA_Y);
    if (r < ZONA_R1_MM)
        return ZONA_BAJA;
    if (r < ZONA_R2_MM)
        return ZONA_MEDIA;
    return ZONA_ALTA;
}

float fert_objetivo(zona_t z)
{
    if (z == ZONA_BAJA)
        return DOSIS_BAJA;
    if (z == ZONA_MEDIA)
        return DOSIS_MEDIA;
    return DOSIS_ALTA;
}

const char *fert_nombre_zona(zona_t z)
{
    if (z == ZONA_BAJA)
        return "LOW";
    if (z == ZONA_MEDIA)
        return "MED";
    return "HIGH";
}

const char *fert_nombre_modo(modo_dosis_t m)
{
    return m == MODO_FIJA ? "FIXED" : "VARIABLE";
}

// Pasadas a lo largo de y. La primera va junto a la esquina blanca (lado +x)
// y las demas se recorren hacia -x. Pares suben (+y), impares bajan (-y).
// Al final de cada pasada hay una vuelta en U hacia -x:
//   subiendo y doblando hacia -x = giro a la izquierda = +180
//   bajando  y doblando hacia -x = giro a la derecha   = -180
int fert_armar_pasadas(waypoint_t *wp, int max)
{
    px_primera = ESQ_BLANCA_X - GRIS_MARGEN_MM;
    float x_limite = ESQ_BLANCA_X - GRIS_LADO_MM + GRIS_MARGEN_MM;
    py_baja = ESQ_BLANCA_Y + GRIS_MARGEN_MM;
    py_alta = ESQ_BLANCA_Y + GRIS_LADO_MM - GRIS_MARGEN_MM;

    int n_pasadas = (int)floorf((px_primera - x_limite) / PASADA_SEP_MM) + 1;
    if (n_pasadas > MAX_PASADAS)
        n_pasadas = MAX_PASADAS;
    if (n_pasadas < 1)
        n_pasadas = 1;
    px_ultima = px_primera - (n_pasadas - 1) * PASADA_SEP_MM;

    int n = 0;
    for (int i = 0; i < n_pasadas && n + 2 <= max; i++)
    {
        float x = px_primera - i * PASADA_SEP_MM;
        bool sube = (i % 2 == 0);
        float y0 = sube ? py_baja : py_alta;
        float y1 = sube ? py_alta : py_baja;
        bool ultima = (i == n_pasadas - 1);
        wp[n++] = (waypoint_t){x, y0, 0.0f, 0.0f}; // recta
        wp[n++] = (waypoint_t){x, y1, 0.0f, ultima ? 0.0f : (sube ? 180.0f : -180.0f)};
    }

    // area de trabajo = lo que barren las pasadas (medio aplicador a cada lado)
    area_x0 = px_ultima - APLICADOR_MM / 2.0f;
    area_y0 = py_baja;
    float ancho = (px_primera - px_ultima) + APLICADOR_MM;
    float alto = py_alta - py_baja;
    nx = (int)ceilf(ancho / CELDA_MM);
    ny = (int)ceilf(alto / CELDA_MM);
    if (nx > MAX_CELDAS_LADO)
        nx = MAX_CELDAS_LADO;
    if (ny > MAX_CELDAS_LADO)
        ny = MAX_CELDAS_LADO;

    printf("FIELD_B passes=%d sep=%.0f x=[%.0f..%.0f] y=[%.0f..%.0f] grid=%dx%d cell=%.0f\n",
           n_pasadas, PASADA_SEP_MM, px_ultima, px_primera, py_baja, py_alta, nx, ny, CELDA_MM);
    return n;
}

void fert_empezar(modo_dosis_t m)
{
    modo = m;
    memset(celdas, 0, sizeof(celdas));
    n_prev = 0;
    gramos = gramos_objetivo = dist_mm = 0.0f;
    printf("FERT_START mode=%s\n", fert_nombre_modo(modo));
}

// indice del cuadrito que contiene (x, y), o -1 si esta fuera del area
static int celda_de(float x, float y)
{
    int i = (int)floorf((x - area_x0) / CELDA_MM);
    int j = (int)floorf((y - area_y0) / CELDA_MM);
    if (i < 0 || i >= nx || j < 0 || j >= ny)
        return -1;
    return j * MAX_CELDAS_LADO + i;
}

float fert_paso(float t, float x, float y, float th, float v_mms, float dt, int pasada)
{
    zona_t z = fert_zona(x, y);
    float objetivo = fert_objetivo(z);
    float dosis = (modo == MODO_FIJA) ? DOSIS_FIJA : objetivo;

    // solo se aplica mientras avanza (en los giros en su lugar no)
    bool aplicando = v_mms > 20.0f;
    if (!aplicando)
        dosis = 0.0f;

    // kg/ha * m^2 / 10000 = kg  ->  x1000 = g
    float area_m2 = (APLICADOR_MM / 1000.0f) * (v_mms / 1000.0f) * dt;
    gramos += dosis * area_m2 / 10.0f;
    if (aplicando)
        gramos_objetivo += objetivo * area_m2 / 10.0f;
    dist_mm += v_mms * dt;

    // cuadritos que tapa el aplicador: centro y las dos orillas (perpendicular)
    int ids[3], n = 0;
    if (aplicando)
    {
        float px = -sinf(th), py = cosf(th);
        for (int k = -1; k <= 1; k++)
        {
            float off = k * (APLICADOR_MM / 2.0f - 5.0f);
            int id = celda_de(x + px * off, y + py * off);
            if (id < 0)
                continue;
            bool repetido = false;
            for (int q = 0; q < n; q++)
                if (ids[q] == id)
                    repetido = true;
            if (!repetido)
                ids[n++] = id;
        }
    }
    for (int q = 0; q < n; q++)
    {
        celda_t *c = &celdas[ids[q] / MAX_CELDAS_LADO][ids[q] % MAX_CELDAS_LADO];
        // nueva visita solo si en el paso anterior no estaba en este cuadrito
        bool seguia = false;
        for (int r = 0; r < n_prev; r++)
            if (prev[r] == ids[q])
                seguia = true;
        if (!seguia && c->visitas < 255)
            c->visitas++;
        c->suma_dosis += dosis;
        if (c->muestras < 65535)
            c->muestras++;
    }
    for (int q = 0; q < n; q++)
        prev[q] = ids[q];
    n_prev = n;

    float r = hypotf(x - ESQ_BLANCA_X, y - ESQ_BLANCA_Y);
    // linea para el dashboard (cada 0.1 s)
    printf("FERT,%.2f,%.0f,%.0f,%.1f,%d,%s,%.0f,%.0f,%.0f,%.2f,%s\n",
           t, x, y, th * 57.29578f, pasada, fert_nombre_zona(z), objetivo, dosis, r,
           gramos, fert_nombre_modo(modo));
    return dosis;
}

void fert_terminar(float t)
{
    int total = nx * ny, cubiertas = 0, dobles = 0, ok = 0, arriba = 0, abajo = 0;

    printf("FERT_CELL_BEGIN %d %d %.0f %.0f %.0f\n", nx, ny, area_x0, area_y0, CELDA_MM);
    for (int j = 0; j < ny; j++)
    {
        for (int i = 0; i < nx; i++)
        {
            celda_t *c = &celdas[j][i];
            float cx = area_x0 + (i + 0.5f) * CELDA_MM;
            float cy = area_y0 + (j + 0.5f) * CELDA_MM;
            float objetivo = fert_objetivo(fert_zona(cx, cy));
            float prom = c->muestras ? c->suma_dosis / c->muestras : 0.0f;
            if (c->visitas > 0)
            {
                cubiertas++;
                if (c->visitas >= 2)
                    dobles++;
                if (prom > objetivo * (1.0f + TOLERANCIA_DOSIS))
                    arriba++;
                else if (prom < objetivo * (1.0f - TOLERANCIA_DOSIS))
                    abajo++;
                else
                    ok++;
            }
            // i, j, centro x, centro y, objetivo, dosis promedio, veces que paso
            printf("FERT_CELL,%d,%d,%.0f,%.0f,%.0f,%.1f,%u\n",
                   i, j, cx, cy, objetivo, prom, c->visitas);
        }
    }
    printf("FERT_CELL_END\n");

    float pct = total ? 100.0f * cubiertas / total : 0.0f;
    float pct_dobles = total ? 100.0f * dobles / total : 0.0f;
    printf("FERT_SUM,mode=%s,time=%.1f,dist_m=%.2f,coverage=%.1f,double=%.1f,"
           "applied_g=%.2f,target_g=%.2f,ok=%d,over=%d,under=%d,missed=%d,cells=%d\n",
           fert_nombre_modo(modo), t, dist_mm / 1000.0f, pct, pct_dobles,
           gramos, gramos_objetivo, ok, arriba, abajo, total - cubiertas, total);
}