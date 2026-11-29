// Vuelta completa siguiendo los waypoints con la camara (partes C y D).
// Compilado con SOLO_PARTE_A hace la prueba de 50 cm de la parte A.
//
// Arranca solo en cuanto llegan datos de la camara y corre una vez.
// Cualquier boton (A o B) lo detiene.
#include <stdio.h>
#include <math.h>
#include "pico/stdlib.h"
#include <pololu_zumo_2040_robot.h>
#include "camera.h"
#include "route.h"
#include "config.h"
#include "waypoints.h"

#define DT_MS  10
#define DT_S   (DT_MS / 1000.0f)

// ojo: el CAN usa GP0-GP3, por eso aqui no se usa la pantalla,
// los LEDs RGB ni el boton C

static ruta_t ruta;
static hist_t hist;

static void mover(float v, float w) {
    float izq, der;
    ruedas(v, w, &izq, &der);
    motors_set_speeds((int32_t)(izq / MMS_POR_UNIDAD), (int32_t)(der / MMS_POR_UNIDAD));
    // se guarda lo que de verdad se mando (ya con saturacion)
    hist_guardar(&hist, (izq + der) / 2.0f, (der - izq) / ANCHO_ORUGAS_MM);
}

// arma la ruta, devuelve NULL si todo bien o el motivo por el que no puede arrancar
static const char *preparar_ruta(void) {
#ifdef SOLO_PARTE_A
    // parte A: de (x, y) a (x, y + 50 cm)
    ruta_recta(&ruta, cam.x, cam.y, cam.x, cam.y + DISTANCIA_A_MM, CAM_HAND);
    printf("Part A: start (%.0f, %.0f) target (%.0f, %.0f)\n",
           cam.x, cam.y, cam.x, cam.y + DISTANCIA_A_MM);
    return NULL;
#else
    if (!WAYPOINTS_CALIBRADOS)
        return "Waypoints not captured yet (run zumo_capturar and fill waypoints.h)";
    float d = hypotf(cam.x - WAYPOINTS[WP_INICIO].x_mm, cam.y - WAYPOINTS[WP_INICIO].y_mm);
    if (d > ARRANQUE_MAX_MM) {
        static char msg[48];
        snprintf(msg, sizeof(msg), "Too far from start P14: %.0f mm", d);
        return msg;
    }
    ruta_vuelta(&ruta, WAYPOINTS, NUM_WP, WP_INICIO, CAM_HAND);
    return NULL;
#endif
}

int main(void) {
    stdio_init_all();
    sleep_ms(2000);

    motors_init();
    motors_set_speeds(0, 0);

    camera_init();

    button boton_a = BUTTON_INIT(button_a_is_pressed);
    button boton_b = BUTTON_INIT(button_b_is_pressed);
    boton_a.debounce_us = 30000;
    boton_b.debounce_us = 30000;

    const perfil_t perfil = PERFIL;
    bool corriendo = false;
    bool terminado = false;       // solo corre una vez despues de prender
    bool sin_camara = false;
    absolute_time_t t_inicio = get_absolute_time();
    float ultimo_tiempo = 0.0f;
    int wp_anterior = -1;
    int ciclo = 0;

    printf("Ready. Starts automatically when camera data arrives; A or B = stop\n");

    absolute_time_t siguiente = get_absolute_time();
    while (true) {
        siguiente = delayed_by_ms(siguiente, DT_MS);
        sleep_until(siguiente);
        ciclo++;

        camera_leer(corriendo);
        bool a = button_check(&boton_a) == 1;
        bool b = button_check(&boton_b) == 1;

        if (!corriendo) {
            // arranca solo en cuanto llega la camara
            if (!terminado && cam_fresca()) {
                camera_leer(false);
                const char *error = preparar_ruta();
                if (error == NULL) {
                    sleep_ms(500);
                    camera_leer(false);
                    hist_limpiar(&hist);
                    corriendo = true;
                    wp_anterior = -1;
                    t_inicio = get_absolute_time();
                    siguiente = get_absolute_time();
                    printf("START cam_offset=%.0f\n", CAM_ANGLE_OFFSET_DEG);
                    continue;
                }
                if (ciclo % 100 == 0) printf("Cannot start: %s\n", error);
            }
            yellow_led(cam_fresca());  // prendido = si llega la camara
            if (ciclo % 100 == 0) {
                printf("cam=%s x=%.0f y=%.0f ang=%.1f last_time=%.2f s\n",
                       cam_fresca() ? "OK" : "--", cam.x, cam.y,
                       cam_ang_deg, ultimo_tiempo);
            }
            continue;
        }

        // paro manual
        if (a || b) {
            motors_set_speeds(0, 0);
            corriendo = false;
            terminado = true;
            printf("Stopped by user\n");
            continue;
        }

        // sin medicion fresca no se mueve
        if (!cam_fresca()) {
            motors_set_speeds(0, 0);
            ruta.v = 0.0f;
            hist_guardar(&hist, 0.0f, 0.0f);
            if (!sin_camara) printf("LPdata timeout: stopped\n");
            sin_camara = true;
            continue;
        }
        sin_camara = false;

        float edad = absolute_time_diff_us(cam_t, get_absolute_time()) / 1e6f;
        pose_t pose = hist_predecir(&hist, cam, edad + LATENCIA_S, DT_S, CAM_HAND);

        float v = 0.0f, w = 0.0f;
        ruta_estado_t estado;

#ifdef SOLO_PARTE_A
        // linea recta hasta la meta, solo usa x e y (no depende de la convencion del angulo)
        float meta = ruta.seg[0].by;
        float y_est = cam.y + (ruta.v * (edad + LATENCIA_S));
        estado = y_est >= meta ? RUTA_TERMINADA : RUTA_SIGUIENDO;
        // por si esta volteado o se va chueco
        ruta.error_lat = cam.x - ruta.seg[0].ax;
        if (fabsf(ruta.error_lat) > FUERA_PISTA_MM || cam.y < ruta.seg[0].ay - 100.0f)
            estado = RUTA_PERDIDA;
        ruta.v = fminf(ruta.v + perfil.acel * DT_S, perfil.v_recta);
        v = ruta.v;
#else
        estado = ruta_paso(&ruta, pose, &perfil, DT_S, &v, &w);
#endif

        if (estado != RUTA_SIGUIENDO) {
            motors_set_speeds(0, 0);
            corriendo = false;
            terminado = true;
            if (estado == RUTA_TERMINADA) {
                ultimo_tiempo = absolute_time_diff_us(t_inicio, get_absolute_time()) / 1e6f;
                printf("DESTINATION REACHED x=%.0f y=%.0f time=%.2f s\n",
                       pose.x, pose.y, ultimo_tiempo);
            } else {
                printf("OFF TRACK going to point #%d, error=%.0f mm\n",
                       ruta.seg[ruta.actual].wp_destino, ruta.error_lat);
            }
            continue;
        }

        mover(v, w);

        if (ruta.actual != wp_anterior) {
            wp_anterior = ruta.actual;
            printf("Target point #%d (turn %.0f deg)\n", ruta.seg[ruta.actual].wp_destino,
                   ruta.seg[ruta.actual].barrido * RAD2DEG);
        }
        // trayectoria medida, para graficarla contra la ruta deseada
        if (ciclo % 10 == 0) {
            printf("TRAJ t=%.2f x=%.0f y=%.0f ang=%.1f e=%.0f v=%.0f w=%.2f\n",
                   absolute_time_diff_us(t_inicio, get_absolute_time()) / 1e6f,
                   cam.x, cam.y, cam_ang_deg, ruta.error_lat, v, w);
        }
    }
}
