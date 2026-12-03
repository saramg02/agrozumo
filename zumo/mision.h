// mision.h - Graneros, campos y grafo para Dijkstra (programa zumo_mision)
//
// Todas las coordenadas estan en mm en el marco de la camara (igual que waypoints.h).
// OJO: los valores marcados MEDIR son una estimacion sacada de la imagen de la pista.
// Hay que medirlos con zumo_capturar (poner el Zumo en el punto y copiar x, y).
#ifndef MISION_H
#define MISION_H

#include "route.h"

// campo A: 1 = vuelta rapida (encoders + giroscopio, vuelta_rapida.c)
//          0 = vuelta con route.c a 100 Hz, la de antes
#ifndef VUELTA_RAPIDA
#define VUELTA_RAPIDA 1
#endif
// antes de la vuelta rapida se alinea en P14 y despues espera una foto fresca
#define ALINEAR_TOL      (6.0f * DEG2RAD)
#define ALINEAR_MAX_MS   8000
#define REPOSO_MS        400

// ---------------- Grafo (REQ-AUD-07 y REQ-CAM-07) ----------------
// Nodos: graneros (rectangulos punteados), entrada/salida de cada campo y dos
// puntos de paso en la franja entre el campo verde y el gris.
enum {
    N_GRANERO_A = 0,   // rectangulo punteado junto al campo verde
    N_GRANERO_B,       // rectangulo punteado junto a la esquina blanca del gris
    N_ENTRADA_A,       // P14, inicio y fin de la vuelta del campo verde
    N_ENTRADA_B,       // inicio del primer arco del campo gris
    N_SALIDA_B,        // fin del ultimo arco del campo gris
    N_PASO_IZQ,        // franja entre campos, lado izquierdo
    N_PASO_DER,        // franja entre campos, lado derecho
    N_NODOS
};

typedef struct { float x, y; const char *nombre; } nodo_t;

// x, y (mm). Las entradas/salidas de los campos se calculan en main_mision.c
// (P14 de waypoints.h y los arcos del gris), aqui solo van los demas.
static const nodo_t NODOS_FIJOS[N_NODOS] = {
    [N_GRANERO_A] = { -680.0f,  1040.0f, "BARN_A"   },  // medido: (-0.68, 1.04) m
    [N_GRANERO_B] = {  670.0f, -1070.0f, "BARN_B"   },  // medido: (0.67, -1.07) m
    [N_ENTRADA_A] = {    0.0f,     0.0f, "ENTRY_A"  },  // = P14 (waypoints.h)
    [N_ENTRADA_B] = {    0.0f,     0.0f, "ENTRY_B"  },  // = inicio del arco 1
    [N_SALIDA_B]  = {    0.0f,     0.0f, "EXIT_B"   },  // = fin del ultimo arco
    [N_PASO_IZQ]  = { -680.0f,   -40.0f, "PASS_L"   },  // MEDIR
    [N_PASO_DER]  = {  680.0f,   -40.0f, "PASS_R"   },  // MEDIR
};

// Aristas (caminos permitidos, en los dos sentidos). El costo es la distancia.
static const int ARISTAS[][2] = {
    { N_GRANERO_A, N_ENTRADA_A },
    { N_GRANERO_A, N_PASO_IZQ  },
    { N_ENTRADA_A, N_PASO_IZQ  },
    { N_PASO_IZQ,  N_PASO_DER  },
    { N_PASO_DER,  N_SALIDA_B  },
    { N_PASO_DER,  N_GRANERO_B },
    { N_GRANERO_B, N_ENTRADA_B },
    { N_GRANERO_B, N_SALIDA_B  },
};
#define N_ARISTAS ((int)(sizeof(ARISTAS) / sizeof(ARISTAS[0])))

// ---------------- Campo B (gris): fertilizacion por zonas ----------------
// El degradado del tapete es un "mapa de prescripcion": claro = dosis baja,
// gris = dosis media, oscuro = dosis alta. El tono depende de la distancia a la
// esquina blanca, asi que las zonas son anillos alrededor de esa esquina.
#define ESQ_BLANCA_X     540.0f    // medido: esquina blanca (0.54, -1.13) m
#define ESQ_BLANCA_Y   -1130.0f
// Tamano del cuadro gris. Desde la esquina blanca el gris va hacia -x y hacia +y.
#define GRIS_LADO_MM    1150.0f    // MEDIR: distancia a la esquina oscura (opuesta)
#define GRIS_MARGEN_MM   150.0f    // distancia de las pasadas a la orilla del gris

// Pasadas paralelas (como tractor): van a lo largo de y, ida y vuelta,
// unidas por vueltas en U de 180 grados. Separacion = ancho del "aplicador".
#define PASADA_SEP_MM    170.0f

// Zonas por distancia a la esquina blanca (mm) y dosis objetivo (kg/ha)
#define ZONA_R1_MM       500.0f    // menos de esto: zona BAJA (claro)
#define ZONA_R2_MM      1000.0f    // menos de esto: zona MEDIA, si no ALTA (oscuro)
#define DOSIS_BAJA        40.0f
#define DOSIS_MEDIA       80.0f
#define DOSIS_ALTA       120.0f
#define DOSIS_FIJA        80.0f    // modo dosis fija: lo mismo en todo el campo

// Aplicador simulado y mapa de cobertura
#define APLICADOR_MM     170.0f    // ancho que "fertiliza" el tractor
#define CELDA_MM  (PASADA_SEP_MM / 2.0f) // cuadritos del mapa: cada pasada tapa 2 columnas
#define TOLERANCIA_DOSIS   0.10f   // +-10 % de la dosis objetivo cuenta como correcta

#endif