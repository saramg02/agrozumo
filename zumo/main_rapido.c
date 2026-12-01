// Vuelta completa rapida (parte D), version con encoders + giroscopio.
// main.c queda igual, esto es otro programa: zumo_rapido.
//
// Lo que cambia contra main.c:
//  - lazo a 500 Hz esperando con time_us_64, sin sleep ni printf en la carrera
//  - la pose sale de encoders + giroscopio y la camara solo la corrige
//  - pure pursuit sobre los mismos tramos, no se detiene a girar en su lugar
//  - perfil de velocidad calculado una vez al inicio (frena justo antes de las curvas)
//  - lazo de giro con el giroscopio y lazo de velocidad por rueda con los encoders
//  - el log TRAJ se guarda en RAM y se imprime cuando termina
//
// Igual que antes: arranca solo cuando llega la camara cerca de P14, corre una vez,
// A o B lo detienen, y se para si deja de llegar la camara.
#include <stdio.h>
#include <math.h>
#include "pico/stdlib.h"
#include <pololu_zumo_2040_robot.h>
#include "camera.h"
#include "route.h"
#include "config_rapido.h"
#include "waypoints.h"
#include "sensores.h"
#include "estimador.h"
#include "pista.h"
#include "control_giro.h"

#define DT_S        (DT_US / 1e6f)

// ojo: el CAN usa GP0-GP3, por eso aqui no se usa la pantalla,
// los LEDs RGB ni el boton C

static pista_t pista;

// log en RAM, se llena durante la vuelta y se imprime al final
typedef struct {
    float t, x, y, ang, e, v, w;
} linea_log_t;
static linea_log_t log_traj[LOG_N];
static int log_n;

// control de las ruedas
static control_giro_t ctl_giro;        // lazo de giro con el giroscopio
static float int_izq, int_der;         // integral de cada rueda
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

// PI por rueda con feedforward (lo que antes se mandaba directo)
static int32_t pi_rueda(float v_obj, float v_med, float *integral) {
    float ff = v_obj / MMS_POR_UNIDAD;
    float err = v_obj - v_med;
    float u = ff + KP_RUEDA * err + KI_RUEDA * *integral;
    // anti windup: solo integra si no esta saturado o si el error lo saca de ahi
    if ((u < MOTORS_MAX_SPEED && u > -MOTORS_MAX_SPEED) || (u >= MOTORS_MAX_SPEED && err < 0) ||
        (u <= -MOTORS_MAX_SPEED && err > 0))
        *integral += err * DT_S;
    return (int32_t)limitar(u, -MOTORS_MAX_SPEED, MOTORS_MAX_SPEED);
}

static void parar(void) {
    motors_set_speeds(0, 0);
}

static void imprimir_log(void) {
    for (int i = 0; i < log_n; i++) {
        const linea_log_t *l = &log_traj[i];
        printf("TRAJ t=%.2f x=%.0f y=%.0f ang=%.1f e=%.0f v=%.0f w=%.2f\n",
               l->t, l->x, l->y, l->ang, l->e, l->v, l->w);
    }
}

// mismo chequeo que main.c, NULL si se puede arrancar
static const char *preparar_ruta(void) {
    if (!WAYPOINTS_CALIBRADOS)
        return "Waypoints not captured yet (run zumo_capturar and fill waypoints.h)";
    float d = hypotf(cam.x - WAYPOINTS[WP_INICIO].x_mm, cam.y - WAYPOINTS[WP_INICIO].y_mm);
    if (d > ARRANQUE_MAX_MM) {
        static char msg[48];
        snprintf(msg, sizeof(msg), "Too far from start P14: %.0f mm", d);
        return msg;
    }
    return NULL;
}

int main(void) {
    stdio_init_all();
    sleep_ms(2000);

    motors_init();
    parar();
    camera_init();
    bool giro = sensores_init();

    // el robot esta quieto al prender, aqui se saca el bias del giroscopio
    giro_calibrar(CALIB_GIRO_N);

    // el perfil se calcula una sola vez, nada de esto se hace durante la vuelta
    pista_armar(&pista, WAYPOINTS, NUM_WP, WP_INICIO, CAM_HAND);

    button boton_a = BUTTON_INIT(button_a_is_pressed);
    button boton_b = BUTTON_INIT(button_b_is_pressed);
    boton_a.debounce_us = 30000;
    boton_b.debounce_us = 30000;

    bool corriendo = false;
    bool terminado = false;
    bool sin_camara = false;
    uint32_t t_inicio = 0;
    float ultimo_tiempo = 0.0f;
    absolute_time_t cam_t_usada = nil_time;
    int32_t izq_ant = 0, der_ant = 0;
    float v_cmd = 0.0f;
    float w_ref = 0.0f;
    uint32_t ciclo = 0;

    printf("Ready (fast). gyro=%s bias=%.2f dps, track %.0f mm, profile lap %.2f s\n",
           giro ? "OK" : "MISSING", giro_bias_dps(), pista.total, pista.t_estimado);

    uint64_t siguiente = time_us_64();
    while (true) {
        // espera activa, sin sleep: el ciclo arranca cada DT_US exactos
        siguiente += DT_US;
        while ((int64_t)(time_us_64() - siguiente) < 0) tight_loop_contents();
        uint32_t ahora = (uint32_t)time_us_64();
        ciclo++;

        camera_leer(corriendo);
        bool a = button_check(&boton_a) == 1;
        bool b = button_check(&boton_b) == 1;

        // ---------------- esperando para arrancar ----------------
        if (!corriendo) {
            giro_ajustar_bias();
            if (!terminado && cam_fresca()) {
                const char *error = preparar_ruta();
                if (error == NULL) {
                    // robot quieto: la foto aunque sea vieja es la pose actual
                    est_init(cam, ahora);
                    pista_armar(&pista, WAYPOINTS, NUM_WP, WP_INICIO, CAM_HAND);
                    control_reset();
                    izq_ant = enc_izq();
                    der_ant = enc_der();
                    v_cmd = 0.0f;
                    w_ref = 0.0f;
                    log_n = 0;
                    sin_camara = false;
                    cam_t_usada = cam_t;
                    t_inicio = ahora;
                    corriendo = true;
                    yellow_led(false);
                    continue;
                }
                if (ciclo % 500 == 0) printf("Cannot start: %s\n", error);
            }
            yellow_led(cam_fresca());
            if (ciclo % 500 == 0) {
                printf("cam=%s x=%.0f y=%.0f ang=%.1f enc=%.0f,%.0f mm gz=%.1f dps gyro=%s "
                       "profile=%.2f s last_time=%.2f s\n",
                       cam_fresca() ? "OK" : "--", cam.x, cam.y, cam_ang_deg,
                       enc_izq() * MM_POR_CUENTA, enc_der() * MM_POR_CUENTA,
                       giro_z() * RAD2DEG, imu_ok() ? "OK" : "MISSING",
                       pista.t_estimado, ultimo_tiempo);
            }
            continue;
        }

        // ---------------- carrera: nada de printf de aqui para abajo ----------------
        if (a || b) {
            parar();
            corriendo = false;
            terminado = true;
            printf("Stopped by user\n");
            imprimir_log();
            continue;
        }

        // sin camara no se mueve, igual que main.c. Sigue cuando vuelva a llegar
        if (!cam_fresca()) {
            parar();
            if (!sin_camara) printf("LPdata timeout: stopped\n");
            sin_camara = true;
            v_cmd = 0.0f;
            control_reset();
            izq_ant = enc_izq();
            der_ant = enc_der();
            continue;
        }
        sin_camara = false;

        // 1) odometria: encoders para el avance, giroscopio para el giro
        int32_t izq = enc_izq(), der = enc_der();
        float d_izq = (izq - izq_ant) * MM_POR_CUENTA;
        float d_der = (der - der_ant) * MM_POR_CUENTA;
        izq_ant = izq;
        der_ant = der;
        float w_med = imu_ok() ? giro_z() : (d_der - d_izq) / ANCHO_ORUGAS_MM / DT_S;
        est_odometria((d_izq + d_der) / 2.0f, w_med * DT_S, CAM_HAND, ahora);

        // velocidad de cada rueda en una ventana de 10 ms (con 2 ms sale muy ruidosa)
        int32_t viejo_izq = enc_hist_izq[enc_hist_i], viejo_der = enc_hist_der[enc_hist_i];
        enc_hist_izq[enc_hist_i] = izq;
        enc_hist_der[enc_hist_i] = der;
        enc_hist_i = (enc_hist_i + 1) % VENTANA_VEL;
        float v_izq_med = (izq - viejo_izq) * MM_POR_CUENTA / (VENTANA_VEL * DT_S);
        float v_der_med = (der - viejo_der) * MM_POR_CUENTA / (VENTANA_VEL * DT_S);

        // 2) llego foto nueva: corrige la pose con lo que vio la camara
        if (!is_nil_time(cam_t) && absolute_time_diff_us(cam_t_usada, cam_t) != 0) {
            cam_t_usada = cam_t;
            est_camara(cam, (uint32_t)to_us_since_boot(cam_t));
        }

        // 3) ruta: pure pursuit + perfil
        pose_t pose = est_pose();
        float v_obj, kappa, e_th;
        ruta_estado_t estado = pista_paso(&pista, pose, v_cmd, &v_obj, &kappa, &e_th);
        if (estado != RUTA_SIGUIENDO) {
            parar();
            corriendo = false;
            terminado = true;
            if (estado == RUTA_TERMINADA) {
                ultimo_tiempo = (ahora - t_inicio) / 1e6f;
                printf("DESTINATION REACHED x=%.0f y=%.0f time=%.2f s (profile %.2f s)\n",
                       pose.x, pose.y, ultimo_tiempo, pista.t_estimado);
                // lo que aprendio el estimador, sirve para corregir config_rapido.h
                printf("LEARNED latency=%.3f s enc_scale=%.3f gyro_scale=%.3f\n",
                       est_latencia(), est_escala_enc(), est_escala_giro());
            } else {
                printf("OFF TRACK going to point #%d, error=%.0f mm\n",
                       pista.base.seg[pista.base.actual].wp_destino, pista.lateral);
            }
            imprimir_log();
            continue;
        }

        // 4) rampa: acelera con A_ACEL, frena hasta el doble de A_FRENO
        if (v_obj > v_cmd) v_cmd = fminf(v_cmd + A_ACEL * DT_S, v_obj);
        else               v_cmd = fmaxf(v_cmd - 2.0f * A_FRENO * DT_S, v_obj);

        // 5) giro: curvatura del camino (feedforward) + correccion de angulo y lateral,
        //    y luego el PI con el giroscopio para que de verdad gire eso
#if CONTROL_STANLEY
        w_ref = limitar(v_cmd * kappa + K_TH * e_th, -W_MAX, W_MAX);
#else
        w_ref = limitar(v_cmd * kappa, -W_MAX, W_MAX);
#endif
        float w_cmd = control_giro_paso(&ctl_giro, w_ref, w_med, imu_ok(), DT_S);

        // 6) ruedas: si una satura se escalan las dos (ruedas() de route.c)
        float v_izq, v_der;
        ruedas(v_cmd, w_cmd, &v_izq, &v_der);
        motors_set_speeds(pi_rueda(v_izq, v_izq_med, &int_izq),
                          pi_rueda(v_der, v_der_med, &int_der));

        // 7) log a RAM, solo numeros
        if (ciclo % LOG_CADA == 0 && log_n < LOG_N) {
            log_traj[log_n++] = (linea_log_t){
                (ahora - t_inicio) / 1e6f, cam.x, cam.y, cam_ang_deg,
                pista.lateral, v_cmd, w_ref };
        }
    }
}
