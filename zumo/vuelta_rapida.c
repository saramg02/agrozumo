// Mismo lazo de carrera que main_rapido.c, ver ese archivo y NOTAS_zumo_rapido.md
#include <stdio.h>
#include <math.h>
#include "pico/stdlib.h"
#include "vuelta_rapida.h"
#include "camera.h"
#include "route.h"
#include "config_rapido.h"
#include "waypoints.h"
#include "sensores.h"
#include "estimador.h"
#include "pista.h"
#include "control_giro.h"
#include "../common/tasklog.h"

#define DT_S        (DT_US / 1e6f)

static pista_t pista;

// log en RAM, se llena durante la vuelta y se imprime al final
typedef struct {
    float t, x, y, ang, e, v, w;
} linea_log_t;
static linea_log_t log_traj[LOG_N];
static int log_n;

// control de las ruedas
static control_giro_t ctl_giro;
static float int_izq, int_der;
static int32_t enc_hist_izq[VENTANA_VEL], enc_hist_der[VENTANA_VEL];
static int enc_hist_i;

static float limitar(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

static void control_reset(void) {
    control_giro_reset(&ctl_giro);
    int_izq = int_der = 0.0f;
    int32_t a = enc_izq(), b = enc_der();
    for (int i = 0; i < VENTANA_VEL; i++) { enc_hist_izq[i] = a; enc_hist_der[i] = b; }
    enc_hist_i = 0;
}

static int32_t pi_rueda(float v_obj, float v_med, float *integral) {
    float ff = v_obj / MMS_POR_UNIDAD;
    float err = v_obj - v_med;
    float u = ff + KP_RUEDA * err + KI_RUEDA * *integral;
    if ((u < MOTORS_MAX_SPEED && u > -MOTORS_MAX_SPEED) || (u >= MOTORS_MAX_SPEED && err < 0) ||
        (u <= -MOTORS_MAX_SPEED && err > 0))
        *integral += err * DT_S;
    return (int32_t)limitar(u, -MOTORS_MAX_SPEED, MOTORS_MAX_SPEED);
}

// mismo formato que las lineas TRAJ de la mision
static void imprimir_log(void) {
    for (int i = 0; i < log_n; i++) {
        const linea_log_t *l = &log_traj[i];
        printf("TRAJ WORK t=%.2f x=%.0f y=%.0f ang=%.1f e=%.0f v=%.0f w=%.2f\n",
               l->t, l->x, l->y, l->ang, l->e, l->v, l->w);
    }
}

void vuelta_rapida_init(void) {
    bool giro = sensores_init();
    giro_calibrar(CALIB_GIRO_N);
    printf("Fast lap: gyro=%s bias=%.2f dps\n", giro ? "OK" : "MISSING", giro_bias_dps());
}

void vuelta_rapida_quieto(void) {
    giro_ajustar_bias();
}

float vuelta_rapida_rumbo_inicial(void) {
    ruta_t r;
    ruta_vuelta(&r, WAYPOINTS, NUM_WP, WP_INICIO, CAM_HAND);
    const segmento_t *s = &r.seg[0];
    // en un arco la tangente del inicio es la cuerda menos medio barrido
    return wrap_pi(atan2f(s->by - s->ay, s->bx - s->ax) - s->barrido / 2.0f);
}

vr_resultado_t vuelta_rapida_correr(button *boton_a, button *boton_b, int *puntos) {
    *puntos = 0;
    if (!cam_fresca() ||
        hypotf(cam.x - WAYPOINTS[WP_INICIO].x_mm, cam.y - WAYPOINTS[WP_INICIO].y_mm) > ARRANQUE_MAX_MM) {
        printf("Fast lap cannot start: no camera or too far from P14\n");
        return VR_PERDIDA;
    }

    pista_armar(&pista, WAYPOINTS, NUM_WP, WP_INICIO, CAM_HAND);
    est_init(cam, (uint32_t)time_us_64());
    control_reset();
    int32_t izq_ant = enc_izq(), der_ant = enc_der();
    float v_cmd = 0.0f, w_ref = 0.0f;
    bool sin_camara = false;
    absolute_time_t cam_t_usada = cam_t;
    uint32_t ciclo = 0;
    uint32_t t_inicio = (uint32_t)time_us_64();
    log_n = 0;
    yellow_led(false);
    printf("Fast lap START, profile %.2f s\n", pista.t_estimado);
    LOG_TASK("fast_lap");

    vr_resultado_t resultado;
    uint64_t siguiente = time_us_64();
    while (true) {
        // espera activa, sin sleep ni printf durante la carrera
        siguiente += DT_US;
        while ((int64_t)(time_us_64() - siguiente) < 0) tight_loop_contents();
        uint32_t ahora = (uint32_t)time_us_64();
        ciclo++;

        camera_leer(true);
        bool a = button_check(boton_a) == 1;
        bool b = button_check(boton_b) == 1;

        if (a || b) {
            motors_set_speeds(0, 0);
            resultado = VR_DETENIDA;
            break;
        }

        if (!cam_fresca()) {
            motors_set_speeds(0, 0);
            if (!sin_camara) printf("LPdata timeout: stopped\n");
            sin_camara = true;
            v_cmd = 0.0f;
            control_reset();
            izq_ant = enc_izq();
            der_ant = enc_der();
            continue;
        }
        sin_camara = false;

        // 1) odometria
        int32_t izq = enc_izq(), der = enc_der();
        float d_izq = (izq - izq_ant) * MM_POR_CUENTA;
        float d_der = (der - der_ant) * MM_POR_CUENTA;
        izq_ant = izq;
        der_ant = der;
        float w_med = imu_ok() ? giro_z() : (d_der - d_izq) / ANCHO_ORUGAS_MM / DT_S;
        est_odometria((d_izq + d_der) / 2.0f, w_med * DT_S, CAM_HAND, ahora);

        int32_t viejo_izq = enc_hist_izq[enc_hist_i], viejo_der = enc_hist_der[enc_hist_i];
        enc_hist_izq[enc_hist_i] = izq;
        enc_hist_der[enc_hist_i] = der;
        enc_hist_i = (enc_hist_i + 1) % VENTANA_VEL;
        float v_izq_med = (izq - viejo_izq) * MM_POR_CUENTA / (VENTANA_VEL * DT_S);
        float v_der_med = (der - viejo_der) * MM_POR_CUENTA / (VENTANA_VEL * DT_S);

        // 2) foto nueva
        if (!is_nil_time(cam_t) && absolute_time_diff_us(cam_t_usada, cam_t) != 0) {
            cam_t_usada = cam_t;
            est_camara(cam, (uint32_t)to_us_since_boot(cam_t));
        }

        // 3) ruta
        pose_t pose = est_pose();
        float v_obj, kappa, e_th;
        ruta_estado_t estado = pista_paso(&pista, pose, v_cmd, &v_obj, &kappa, &e_th);
        if (estado != RUTA_SIGUIENDO) {
            motors_set_speeds(0, 0);
            resultado = estado == RUTA_TERMINADA ? VR_TERMINADA : VR_PERDIDA;
            break;
        }

        // 4) rampa
        if (v_obj > v_cmd) v_cmd = fminf(v_cmd + A_ACEL * DT_S, v_obj);
        else               v_cmd = fmaxf(v_cmd - 2.0f * A_FRENO * DT_S, v_obj);

        // 5) giro
#if CONTROL_STANLEY
        w_ref = limitar(v_cmd * kappa + K_TH * e_th, -W_MAX, W_MAX);
#else
        w_ref = limitar(v_cmd * kappa, -W_MAX, W_MAX);
#endif
        float w_cmd = control_giro_paso(&ctl_giro, w_ref, w_med, imu_ok(), DT_S);

        // 6) ruedas
        float v_izq, v_der;
        ruedas(v_cmd, w_cmd, &v_izq, &v_der);
        motors_set_speeds(pi_rueda(v_izq, v_izq_med, &int_izq),
                          pi_rueda(v_der, v_der_med, &int_der));

        // 7) log a RAM
        if (ciclo % LOG_CADA == 0 && log_n < LOG_N) {
            log_traj[log_n++] = (linea_log_t){
                (ahora - t_inicio) / 1e6f, cam.x, cam.y, cam_ang_deg,
                pista.lateral, v_cmd, w_ref };
        }
    }

    float tiempo = ((uint32_t)time_us_64() - t_inicio) / 1e6f;
    *puntos = resultado == VR_TERMINADA ? pista.base.n : pista.base.actual;
    imprimir_log();
#if TASK_LOG
    // dentro de la vuelta no se imprime, el conteo se reporta al final
    printf("[TASK] fast_lap done core=%u cycles=%lu\n", get_core_num(), (unsigned long)ciclo);
#endif
    for (int i = 1; i <= *puntos; i++) printf("WORK point %d/%d done\n", i, pista.base.n);
    if (resultado == VR_TERMINADA) {
        printf("Fast lap time=%.2f s (profile %.2f s)\n", tiempo, pista.t_estimado);
        printf("LEARNED latency=%.3f s enc_scale=%.3f gyro_scale=%.3f\n",
               est_latencia(), est_escala_enc(), est_escala_giro());
    } else if (resultado == VR_PERDIDA) {
        printf("OFF TRACK going to point #%d, error=%.0f mm\n",
               pista.base.seg[pista.base.actual].wp_destino, pista.lateral);
    }
    return resultado;
}
