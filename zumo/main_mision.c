// main_mision.c - Mision completa con comando de audio (programa zumo_mision)
//
// 1) ESPERANDO: el Zumo esta en un granero y espera el tono por CAN (ID 0x200).
//      900 Hz  -> campo A (verde)     1200 Hz -> campo B (gris)
// 2) IDA:      Dijkstra del granero mas cercano a la entrada del campo (REQ-AUD-07)
// 3) TRABAJO:  campo A = la vuelta de waypoints.h (zigzag de los surcos)
//              campo B = fertilizacion por zonas: pasadas paralelas y dosis segun
//              el mapa de prescripcion (claro = baja, gris = media, oscuro = alta)
//              Cuenta los puntos de trabajo completados (REQ-CAM-06)
// 4) REGRESO:  Dijkstra de la salida del campo a su granero (REQ-CAM-07)
// Despues del campo A se va solo al granero B y ahi espera el tono (IR_A_GRANERO_B).
// Luego vuelve a ESPERANDO y acepta otro tono. Boton A o B = paro y espera.
// En ESPERANDO, el boton A cambia el modo de dosis del campo B: VARIABLE <-> FIJA
// (para comparar las dos corridas en el dashboard).
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "pico/stdlib.h"
#include <pololu_zumo_2040_robot.h>
#include "camera.h"
#include "route.h"
#include "config.h"
#include "waypoints.h"
#include "mision.h"
#include "dijkstra.h"
#include "fertilizar.h"
#include "vuelta_rapida.h"
#include "sensores.h"
#include "control_giro.h"
#include "zumbador.h"
#include "../common/tasklog.h"
#include "../common/zumo_can.h"
#include "mcp2515.h"
#if TASK_LOG
extern tasklog_isr_t tl_encoder;   // sensores.c
#endif

#define DT_MS  10
#define DT_S   (DT_MS / 1000.0f)

// velocidades entre granero y campo (IDA y REGRESO), mismo formato que PERFIL.
// Si se pasa de P14 bajar el primer valor a 300
#define PERFIL_TRASLADO  { 400.0f, 240.0f, 200.0f, 700.0f, 500.0f }

// ojo: el CAN usa GP0-GP3, por eso no se usa la pantalla, los LEDs RGB ni el boton C

// ALINEAR y REPOSO solo se usan con VUELTA_RAPIDA
typedef enum { ESPERANDO, IDA, TRABAJO, REGRESO, ALINEAR, REPOSO } fase_t;
static const char *NOMBRE_FASE[] = { "WAIT", "GO", "WORK", "RETURN", "ALIGN", "SETTLE" };

static ruta_t ruta;
static hist_t hist;
static nodo_t nodos[N_NODOS];
static float costo[DIJ_MAX_NODOS][DIJ_MAX_NODOS];
static waypoint_t gris[2 * MAX_PASADAS];
static int n_gris = 0;
static waypoint_t camino_wp[DIJ_MAX_NODOS + 1];

static fase_t fase = ESPERANDO;
static int campo = 0;          // 1 = A (verde), 2 = B (gris)
static int puntos_hechos = 0;  // puntos de trabajo completados
static modo_dosis_t modo_dosis = MODO_VARIABLE;
static absolute_time_t t_fase;          // cuando empezo ALINEAR o REPOSO
static absolute_time_t t_alineado;      // desde cuando esta quieto y alineado
static bool alineado = false;
static control_giro_t ctl_alinear;      // lazo del giroscopio para girar en P14

// al terminar el campo A y llegar a su granero, se va solo al granero B y se
// queda esperando el tono de 1200 Hz. 0 = se queda en el granero A
#define IR_A_GRANERO_B 1
#define PAUSA_A_B_MS   1000
static bool seguir_b = false;           // en REPOSO: toca ir al granero B

// por que termino o se detuvo la ultima mision, se repite en ESPERANDO para
// poder conectar el USB despues y verlo. "none" = no ha corrido (o se reinicio)
static const char *ultimo_paro = "none";
static float paro_x, paro_y, paro_ang;

static void anotar_paro(const char *motivo) {
    ultimo_paro = motivo;
    paro_x = cam.x;
    paro_y = cam.y;
    paro_ang = cam_ang_deg;
}

// ---------------- telemetria para el dashboard (por CAN a la Pico) ----------------

static float tel_v = 0.0f, tel_w = 0.0f;   // ultimo comando a los motores

// No espera a que salga el mensaje: si la Pico esta apagada no frena el lazo.
// Si el anterior sigue pendiente se descarta.
static void enviar_telemetria(void) {
    int estado = fase;
    if (fase == ESPERANDO) {
        if (strncmp(ultimo_paro, "off track", 9) == 0 || strncmp(ultimo_paro, "fast lap off", 12) == 0)
            estado = ZT_OFF_TRACK;
        else if (strncmp(ultimo_paro, "button", 6) == 0) estado = ZT_STOPPED;
        else if (strncmp(ultimo_paro, "could not", 9) == 0) estado = ZT_ALIGN_FAILED;
    } else if (!cam_fresca()) {
        estado = ZT_NO_CAMERA;
    }
    bool en_ruta = fase == IDA || fase == TRABAJO || fase == REGRESO;
    int16_t e = en_ruta ? (int16_t)ruta.error_lat : 0;
    int16_t v = (int16_t)tel_v;
    int16_t w = (int16_t)(tel_w * 1000.0f);
    uint8_t d[ZUMO_DLC] = {
        (uint8_t)estado, (uint8_t)((campo & 0x0F) | (zumbador_zona() << 4)),
        (uint8_t)e, (uint8_t)((uint16_t)e >> 8),
        (uint8_t)v, (uint8_t)((uint16_t)v >> 8),
        (uint8_t)w, (uint8_t)((uint16_t)w >> 8),
    };

    if (mcp2515_read_register(MCP2515_TXB0CTRL) & 0x08)
        mcp2515_modify_register(MCP2515_TXB0CTRL, 0x08, 0x00);
    mcp2515_write_register(MCP2515_TXB0SIDH, CAN_ID_ZUMO >> 3);
    mcp2515_write_register(MCP2515_TXB0SIDL, (CAN_ID_ZUMO & 0x07) << 5);
    mcp2515_write_register(MCP2515_TXB0DLC, ZUMO_DLC);
    for (int i = 0; i < ZUMO_DLC; i++) mcp2515_write_register(MCP2515_TXB0D0 + i, d[i]);
    mcp2515_modify_register(MCP2515_TXB0CTRL, 0x08, 0x08);   // pedir envio
}

// ---------------- preparacion ----------------

// Campo B: pasadas paralelas con vueltas en U (fertilizar.c)
static void armar_gris(void) {
    n_gris = fert_armar_pasadas(gris, 2 * MAX_PASADAS);
}

// Nodos y matriz de costos (distancia en mm) para Dijkstra
static void armar_grafo(void) {
    for (int i = 0; i < N_NODOS; i++) nodos[i] = NODOS_FIJOS[i];
    nodos[N_ENTRADA_A].x = WAYPOINTS[WP_INICIO].x_mm;
    nodos[N_ENTRADA_A].y = WAYPOINTS[WP_INICIO].y_mm;
    nodos[N_ENTRADA_B].x = gris[0].x_mm;
    nodos[N_ENTRADA_B].y = gris[0].y_mm;
    nodos[N_SALIDA_B].x  = gris[n_gris - 1].x_mm;
    nodos[N_SALIDA_B].y  = gris[n_gris - 1].y_mm;

    for (int i = 0; i < DIJ_MAX_NODOS; i++)
        for (int j = 0; j < DIJ_MAX_NODOS; j++) costo[i][j] = DIJ_SIN_ARISTA;
    for (int k = 0; k < N_ARISTAS; k++) {
        int a = ARISTAS[k][0], b = ARISTAS[k][1];
        float d = hypotf(nodos[a].x - nodos[b].x, nodos[a].y - nodos[b].y);
        costo[a][b] = d;
        costo[b][a] = d;
    }
}

// ---------------- rutas de cada fase ----------------

// Ruta de Dijkstra desde la posicion actual. Devuelve false si ya esta en el destino.
static bool armar_camino(int origen, int destino) {
    LOG_TASK("route_dijkstra");
    int camino[DIJ_MAX_NODOS];
    float total = 0.0f;
    int m = dijkstra(N_NODOS, costo, origen, destino, camino, &total);
    if (m == 0) {
        printf("No path from %s to %s\n", nodos[origen].nombre, nodos[destino].nombre);
        return false;
    }
    printf("PATH (Dijkstra, %.0f mm):", total);
    for (int i = 0; i < m; i++) printf(" %s", nodos[camino[i]].nombre);
    printf("\n");

    // primer punto = donde esta el robot ahorita, luego los nodos que siguen
    int n = 0;
    camino_wp[n++] = (waypoint_t){ cam.x, cam.y, 0.0f, 0.0f };
    for (int i = 1; i < m; i++)
        camino_wp[n++] = (waypoint_t){ nodos[camino[i]].x, nodos[camino[i]].y, 0.0f, 0.0f };
    if (n < 2) return false;
    ruta_lista(&ruta, camino_wp, n, CAM_HAND);
    return true;
}

static int granero_mas_cercano(void) {
    float da = hypotf(cam.x - nodos[N_GRANERO_A].x, cam.y - nodos[N_GRANERO_A].y);
    float db = hypotf(cam.x - nodos[N_GRANERO_B].x, cam.y - nodos[N_GRANERO_B].y);
    return da <= db ? N_GRANERO_A : N_GRANERO_B;
}

static void empezar(fase_t f) {
    fase = f;
    hist_limpiar(&hist);
    ruta.v = 0.0f;
    printf("PHASE %s (field %c)\n", NOMBRE_FASE[f], campo == 1 ? 'A' : 'B');
}

static void ir_a_trabajo(void) {
    puntos_hechos = 0;
#if VUELTA_RAPIDA
    if (campo == 1) {
        alineado = false;
        control_giro_reset(&ctl_alinear);
        t_fase = get_absolute_time();
        empezar(ALINEAR);
        return;
    }
#endif
    if (campo == 1) {
        ruta_vuelta(&ruta, WAYPOINTS, NUM_WP, WP_INICIO, CAM_HAND);
    } else {
        ruta_lista(&ruta, gris, n_gris, CAM_HAND);
        fert_empezar(modo_dosis);
    }
    empezar(TRABAJO);
}

static void ir_a_regreso(void) {
    int salida  = campo == 1 ? N_ENTRADA_A : N_SALIDA_B;
    int granero = campo == 1 ? N_GRANERO_A : N_GRANERO_B;
    if (armar_camino(salida, granero)) empezar(REGRESO);
    else { printf("MISSION DONE\n"); anotar_paro("mission done"); fase = ESPERANDO; }
}

static void ir_a_campo(int c) {
    campo = c;
    seguir_b = false;
    int origen  = granero_mas_cercano();
    int destino = c == 1 ? N_ENTRADA_A : N_ENTRADA_B;
    if (armar_camino(origen, destino)) empezar(IDA);
    else ir_a_trabajo();    // ya esta en la entrada
}

// ---------------- motores ----------------

static void mover(float v, float w) {
    LOG_TASK("motor_control");
    float izq, der;
    ruedas(v, w, &izq, &der);
    motors_set_speeds((int32_t)(izq / MMS_POR_UNIDAD), (int32_t)(der / MMS_POR_UNIDAD));
    tel_v = v;
    tel_w = w;
    hist_guardar(&hist, (izq + der) / 2.0f, (der - izq) / ANCHO_ORUGAS_MM);
}

static void parar(void) {
    motors_set_speeds(0, 0);
    ruta.v = 0.0f;
    tel_v = tel_w = 0.0f;
    hist_guardar(&hist, 0.0f, 0.0f);
}

// Gira en su lugar. El giroscopio sube la potencia si las orugas se atoran, y en
// el historial se guarda lo que de verdad giro (no lo que se pidio).
static void girar(float w_ref) {
    if (!imu_ok()) {
        // sin giroscopio: al menos 3 rad/s para que no se quede atorado
        mover(0.0f, copysignf(fmaxf(fabsf(w_ref), 3.0f), w_ref));
        return;
    }
    float w_med = giro_z();
    float w_cmd = control_giro_paso(&ctl_alinear, w_ref, w_med, true, DT_S);
    w_cmd = fminf(fmaxf(w_cmd, -W_MAX), W_MAX);
    mover(0.0f, w_cmd);
    hist.w[(hist.i - 1 + HIST_N) % HIST_N] = w_med;
}

// Campo gris: radio con la camara contra lectura de los sensores de linea.
// Sirve para la curva de calibracion reflectancia -> radio (REQ-LOC-07/08)
// y para ver en el dashboard que el sensor "confirma" la zona del mapa.
static void registrar_gris(float t) {
    line_sensors_read();
    float suma = 0.0f;
    for (int i = 0; i < 5; i++) suma += line_sensors[i];
    float r_cam = hypotf(cam.x - ESQ_BLANCA_X, cam.y - ESQ_BLANCA_Y);
    printf("GRAY t=%.2f r_cam=%.0f ir_avg=%.0f s=%u,%u,%u,%u,%u\n", t, r_cam, suma / 5.0f,
           line_sensors[0], line_sensors[1], line_sensors[2], line_sensors[3], line_sensors[4]);
}

int main(void) {
    stdio_init_all();
    sleep_ms(2000);
    LOG_WAIT_USB();
    LOG_TASK("boot_main");

    motors_init();
    motors_set_speeds(0, 0);
    camera_init();
    zumbador_init();
#if VUELTA_RAPIDA
    vuelta_rapida_init();       // el robot debe estar quieto al prender
#endif

    button boton_a = BUTTON_INIT(button_a_is_pressed);
    button boton_b = BUTTON_INIT(button_b_is_pressed);
    boton_a.debounce_us = 30000;
    boton_b.debounce_us = 30000;

    armar_gris();
    armar_grafo();
    const perfil_t perfil = PERFIL;
    const perfil_t perfil_traslado = PERFIL_TRASLADO;

    printf("Mission ready. Put the Zumo in a barn and play the tone: 900 Hz = field A, 1200 Hz = field B\n");
    printf("Field B = variable-rate fertilizing. Button A while waiting toggles VARIABLE/FIXED dose\n");
    for (int i = 0; i < N_NODOS; i++)
        printf("node %s (%.0f, %.0f)\n", nodos[i].nombre, nodos[i].x, nodos[i].y);

    absolute_time_t t_inicio = get_absolute_time();
    int ciclo = 0, actual_prev = -1;
    float dosis_actual = 0.0f;
    bool sin_camara = false;

    absolute_time_t siguiente = get_absolute_time();
    while (true) {
        siguiente = delayed_by_ms(siguiente, DT_MS);
        sleep_until(siguiente);
        ciclo++;

        LOG_TASK("control_loop");
        LOG_ISR_REPORT("encoder_isr", tl_encoder);
        LOG_TASK("can_rx_poll");
        camera_leer(fase != ESPERANDO);
#if TASK_LOG
        static absolute_time_t cam_vista;
        if (cam_fresca() && absolute_time_diff_us(cam_vista, cam_t) != 0) {
            cam_vista = cam_t;
            LOG_TASK("camera_pose_rx");
        }
#endif
        bool btn_a = button_check(&boton_a) == 1;
        bool btn_b = button_check(&boton_b) == 1;
        bool boton = btn_a || btn_b;
        float mag, snr;
        int tono = tono_tomar(&mag, &snr);
        if (tono != 0) LOG_TASK("tone_command_rx");

        // pitidos solo mientras se trabaja el campo B; va antes de cualquier
        // continue para que el zumbador nunca se quede prendido
        zumbador_paso(fase == TRABAJO && campo == 2);
        if (ciclo % 10 == 5) enviar_telemetria();

        // ---- esperando el tono en el granero ----
        if (fase == ESPERANDO) {
#if VUELTA_RAPIDA
            vuelta_rapida_quieto();
#endif
            yellow_led(cam_fresca());
            // boton A: cambiar modo de dosis del campo B
            if (btn_a) {
                modo_dosis = (modo_dosis == MODO_VARIABLE) ? MODO_FIJA : MODO_VARIABLE;
                printf("MODE %s (field B dose)\n", fert_nombre_modo(modo_dosis));
                // 1 parpadeo = variable, 2 = fija
                int veces = (modo_dosis == MODO_VARIABLE) ? 1 : 2;
                for (int k = 0; k < veces; k++) {
                    yellow_led(false); sleep_ms(150);
                    yellow_led(true);  sleep_ms(150);
                }
                siguiente = get_absolute_time();
            }
            if (tono == 1 || tono == 2) {
                printf("TONE field %c received (mag=%.1f, snr=%.0f dB)\n",
                       tono == 1 ? 'A' : 'B', mag, snr);
                if (!cam_fresca()) {
                    printf("No camera data, cannot start\n");
                } else {
                    ir_a_campo(tono);
                    t_inicio = get_absolute_time();
                    actual_prev = -1;
                    siguiente = get_absolute_time();
                }
            }
            if (ciclo % 100 == 0) {
                printf("WAIT cam=%s x=%.0f y=%.0f mode=%s\n", cam_fresca() ? "OK" : "--",
                       cam.x, cam.y, fert_nombre_modo(modo_dosis));
                printf("LAST STOP: %s (x=%.0f y=%.0f ang=%.0f points=%d gyro=%s)\n", ultimo_paro,
                       paro_x, paro_y, paro_ang, puntos_hechos, imu_ok() ? "OK" : "MISSING");
            }
            continue;
        }

        if (tono != 0) printf("Tone ignored, mission in progress\n");

        // ---- paro manual ----
        if (boton) {
            parar();
            yellow_led(false);
            fase = ESPERANDO;
            anotar_paro("button");
            printf("Stopped by user, waiting for a tone\n");
            continue;
        }

        // ---- sin camara no se mueve ----
        if (!cam_fresca()) {
            parar();
            if (!sin_camara) printf("LPdata timeout: stopped\n");
            sin_camara = true;
            continue;
        }
        sin_camara = false;
        // LED: prendido en misión; en el campo B parpadea segun la dosis
        if (!(fase == TRABAJO && campo == 2)) yellow_led(true);

        float edad = absolute_time_diff_us(cam_t, get_absolute_time()) / 1e6f;
        pose_t pose = hist_predecir(&hist, cam, edad + LATENCIA_S, DT_S, CAM_HAND);
        float v = 0.0f, w = 0.0f;
        float t;
        if (fase == TRABAJO && campo == 2) zumbador_posicion(pose.x, pose.y);

#if VUELTA_RAPIDA
        // girar en su lugar en P14, quedarse quieto y arrancar la vuelta rapida
        if (fase == ALINEAR) {
            if (absolute_time_diff_us(t_fase, get_absolute_time()) > ALINEAR_MAX_MS * 1000) {
                parar();
                yellow_led(false);
                anotar_paro("could not align at P14");
                printf("Could not align at P14. Waiting for a tone\n");
                fase = ESPERANDO;
                continue;
            }
            float err = wrap_pi(vuelta_rapida_rumbo_inicial() - pose.th);
            if (!alineado && fabsf(err) < ALINEAR_TOL) {
                alineado = true;
                t_alineado = get_absolute_time();
            }
            if (!alineado) {
                float mag_w = fminf(fmaxf(3.0f * fabsf(err), 1.5f), 2.5f);
                girar(CAM_HAND * copysignf(mag_w, err));
                continue;
            }
            parar();
            if (absolute_time_diff_us(t_alineado, get_absolute_time()) < REPOSO_MS * 1000) continue;
            // ya quieto la foto es la pose actual, si no quedo bien se corrige
            if (fabsf(wrap_pi(vuelta_rapida_rumbo_inicial() - cam.th)) > 2.0f * ALINEAR_TOL) {
                alineado = false;
                control_giro_reset(&ctl_alinear);
                continue;
            }
            empezar(TRABAJO);
            // la vuelta rapida no manda telemetria, se avisa antes de entrar
            sleep_ms(5);
            enviar_telemetria();
            vr_resultado_t r = vuelta_rapida_correr(&boton_a, &boton_b, &puntos_hechos);
            parar();
            tono_tomar(NULL, NULL);     // los tonos durante la vuelta se descartan
            siguiente = get_absolute_time();
            if (r == VR_TERMINADA) {
                t = absolute_time_diff_us(t_inicio, get_absolute_time()) / 1e6f;
                printf("WORK done: %d/%d points, time=%.2f s\n", puntos_hechos, NUM_WP, t);
                t_fase = get_absolute_time();
                fase = REPOSO;
            } else {
                anotar_paro(r == VR_DETENIDA ? "button in fast lap"
                                             : "fast lap off track or too far from P14");
                if (r == VR_DETENIDA) printf("Stopped by user, waiting for a tone\n");
                yellow_led(false);
                fase = ESPERANDO;
            }
            continue;
        }
        // la camara llega tarde: esperar quieto antes de planear el regreso
        if (fase == REPOSO && !seguir_b) {
            parar();
            if (absolute_time_diff_us(t_fase, get_absolute_time()) >= REPOSO_MS * 1000) ir_a_regreso();
            continue;
        }
#endif
        // quieto en el granero A antes de salir solo al granero B
        if (fase == REPOSO && seguir_b) {
            parar();
            if (absolute_time_diff_us(t_fase, get_absolute_time()) >= PAUSA_A_B_MS * 1000) {
                seguir_b = false;
                campo = 2;    // al llegar no vuelve a encadenar, queda esperando
                if (armar_camino(granero_mas_cercano(), N_GRANERO_B)) empezar(REGRESO);
                else fase = ESPERANDO;
                siguiente = get_absolute_time();
            }
            continue;
        }
        const perfil_t *pf = (fase == IDA || fase == REGRESO) ? &perfil_traslado : &perfil;
        ruta_estado_t estado = ruta_paso(&ruta, pose, pf, DT_S, &v, &w);
        t = absolute_time_diff_us(t_inicio, get_absolute_time()) / 1e6f;

        // puntos de trabajo completados (REQ-CAM-06)
        if (fase == TRABAJO && ruta.actual != actual_prev) {
            if (actual_prev >= 0) {
                puntos_hechos++;
                printf("WORK point %d/%d done\n", puntos_hechos, ruta.n);
            }
            actual_prev = ruta.actual;
        }

        if (estado == RUTA_PERDIDA) {
            parar();
            yellow_led(false);
            anotar_paro(fase == IDA ? "off track going to field"
                        : fase == REGRESO ? "off track returning to barn" : "off track in field");
            printf("OFF TRACK in phase %s, error=%.0f mm. Waiting for a tone\n",
                   NOMBRE_FASE[fase], ruta.error_lat);
            fase = ESPERANDO;
            continue;
        }

        if (estado == RUTA_TERMINADA) {
            parar();
            if (fase == IDA) {
                ir_a_trabajo();
                actual_prev = -1;
            } else if (fase == TRABAJO) {
                puntos_hechos = ruta.n;
                printf("WORK done: %d/%d points, time=%.2f s\n", puntos_hechos, ruta.n, t);
                if (campo == 2) fert_terminar(t);
                ir_a_regreso();
            } else {
                anotar_paro("back in barn, mission complete");
                printf("BACK IN BARN, total time=%.2f s\n", t);
                if (IR_A_GRANERO_B && campo == 1) {
                    printf("Field A done, going to barn B to wait for 1200 Hz\n");
                    seguir_b = true;
                    t_fase = get_absolute_time();
                    fase = REPOSO;
                } else {
                    yellow_led(false);
                    fase = ESPERANDO;
                }
            }
            continue;
        }

        mover(v, w);

        if (ciclo % 10 == 0) {
            printf("TRAJ %s t=%.2f x=%.0f y=%.0f ang=%.1f e=%.0f v=%.0f w=%.2f\n",
                   NOMBRE_FASE[fase], t, cam.x, cam.y, cam_ang_deg, ruta.error_lat, v, w);
            if (fase == TRABAJO && campo == 2) {
                // pasada: tramos pares = rectas, impares = vueltas en U
                int pasada = ruta.actual / 2 + 1;
                dosis_actual = fert_paso(t, cam.x, cam.y, pose.th, ruta.v, 0.1f, pasada);
                registrar_gris(t);
            }
        }

        // campo B: el LED parpadea mas rapido entre mas dosis (baja lento, alta rapido)
        if (fase == TRABAJO && campo == 2) {
            int periodo = dosis_actual >= DOSIS_ALTA ? 10 : dosis_actual >= DOSIS_MEDIA ? 25 : 50;
            if (dosis_actual <= 0.0f) yellow_led(true);
            else yellow_led((ciclo / periodo) % 2 == 0);
        }
    }
}