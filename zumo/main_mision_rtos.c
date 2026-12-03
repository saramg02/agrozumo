// main_mision_rtos.c - La mision de main_mision.c repartida en tareas de FreeRTOS
// (programa zumo_mision_rtos). La logica de la mision es la misma; si se cambia
// algo en main_mision.c hay que copiarlo aqui.
//
//   tarea        prio  periodo      que hace
//   can_rx        4    5 ms         lee el CAN: pose de la camara y tono
//   control       3    10 ms        estados de la mision, ruta y motores
//   zumbador      2    cola/10 ms   pitidos por zona del campo B
//   telemetria    2    cola         manda el estado por CAN a la Pico
//   monitor       1    5 s          pila libre de cada tarea
//
//   m_camara  mutex: pose de la camara (cam, cam_t) y bus SPI del MCP2515
//   sem_tono  semaforo binario: can_rx avisa a control que llego un tono
//   q_tono, q_zumbador, q_telemetria: colas de 1 elemento (se queda el mas nuevo)
//
// Un solo nucleo (ver rtos/FreeRTOSConfig.h).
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
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "../common/rtos_log.h"
#include "sensores.h"
#include "control_giro.h"
#include "zumbador.h"
#include "../common/tasklog.h"
#include "../common/zumo_can.h"
#include "mcp2515.h"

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

static volatile fase_t fase = ESPERANDO;   // can_rx la lee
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

// ---------------- comunicacion entre tareas ----------------
typedef struct { int campo; float mag, snr; } msg_tono_t;
typedef struct { bool activo, hay_pos; float x, y; } msg_zumbador_t;
typedef struct { uint8_t d[ZUMO_DLC]; } msg_tel_t;

static SemaphoreHandle_t m_camara, sem_tono;
static QueueHandle_t q_tono, q_zumbador, q_telemetria;
static TaskHandle_t h_can, h_control, h_zumbador, h_tel, h_monitor;

// arma el mensaje con el estado actual (lo hace la tarea control)
static msg_tel_t armar_telemetria(void) {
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
    msg_tel_t msg = { {
        (uint8_t)estado, (uint8_t)((campo & 0x0F) | (zumbador_zona() << 4)),
        (uint8_t)e, (uint8_t)((uint16_t)e >> 8),
        (uint8_t)v, (uint8_t)((uint16_t)v >> 8),
        (uint8_t)w, (uint8_t)((uint16_t)w >> 8),
    } };
    return msg;
}

// No espera a que salga el mensaje: si la Pico esta apagada no frena el lazo.
// Si el anterior sigue pendiente se descarta. Llamar con m_camara tomado.
static void mandar_can_telemetria(const uint8_t d[ZUMO_DLC]) {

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

// ---------------- tareas de apoyo ----------------

// Lee el MCP2515 (pose y tono). Durante la vuelta rapida se queda esperando
// m_camara, porque ese lazo lee la camara por su cuenta.
static void tarea_can_rx(void *arg) {
    (void)arg;
    TickType_t ultimo = xTaskGetTickCount();
    while (true) {
        vTaskDelayUntil(&ultimo, pdMS_TO_TICKS(5));
        RTOS_LOG();
        msg_tono_t t = { 0 };
        xSemaphoreTake(m_camara, portMAX_DELAY);
        camera_leer(fase != ESPERANDO);
        t.campo = tono_tomar(&t.mag, &t.snr);
        xSemaphoreGive(m_camara);
        if (t.campo != 0) {
            xQueueOverwrite(q_tono, &t);
            xSemaphoreGive(sem_tono);
        }
    }
}

static void tarea_zumbador(void *arg) {
    (void)arg;
    msg_zumbador_t m = { 0 };
    bool activo = false;
    while (true) {
        RTOS_LOG();
        // espera un mensaje o 10 ms, asi los pitidos terminan a tiempo
        if (xQueueReceive(q_zumbador, &m, pdMS_TO_TICKS(10)) == pdTRUE) {
            activo = m.activo;
            if (m.activo && m.hay_pos) zumbador_posicion(m.x, m.y);
        }
        zumbador_paso(activo);
    }
}

static void tarea_telemetria(void *arg) {
    (void)arg;
    msg_tel_t msg;
    while (true) {
        xQueueReceive(q_telemetria, &msg, portMAX_DELAY);
        RTOS_LOG();
        xSemaphoreTake(m_camara, portMAX_DELAY);
        mandar_can_telemetria(msg.d);
        xSemaphoreGive(m_camara);
    }
}

static void tarea_monitor(void *arg) {
    (void)arg;
    TickType_t ultimo = xTaskGetTickCount();
    while (true) {
        vTaskDelayUntil(&ultimo, pdMS_TO_TICKS(5000));
        RTOS_LOG();
        printf("STACK free words: can_rx=%u control=%u zumbador=%u telemetria=%u monitor=%u heap=%u B\n",
               (unsigned)uxTaskGetStackHighWaterMark(h_can),
               (unsigned)uxTaskGetStackHighWaterMark(h_control),
               (unsigned)uxTaskGetStackHighWaterMark(h_zumbador),
               (unsigned)uxTaskGetStackHighWaterMark(h_tel),
               (unsigned)uxTaskGetStackHighWaterMark(h_monitor),
               (unsigned)xPortGetFreeHeapSize());
    }
}

// si algo truena, primero se paran los motores
void vApplicationStackOverflowHook(TaskHandle_t t, char *nombre) {
    (void)t;
    motors_set_speeds(0, 0);
    panic("stack overflow in %s", nombre);
}

void vApplicationMallocFailedHook(void) {
    motors_set_speeds(0, 0);
    panic("FreeRTOS heap exhausted");
}

// ---------------- tarea de control (la mision) ----------------

static void tarea_control(void *arg) {
    (void)arg;
    button boton_a = BUTTON_INIT(button_a_is_pressed);
    button boton_b = BUTTON_INIT(button_b_is_pressed);
    boton_a.debounce_us = 30000;
    boton_b.debounce_us = 30000;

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

    TickType_t ultimo = xTaskGetTickCount();
    // el mutex se tiene durante toda la vuelta del lazo y se suelta al dormir,
    // asi cam no cambia a medio calculo
    xSemaphoreTake(m_camara, portMAX_DELAY);
    while (true) {
        xSemaphoreGive(m_camara);
        vTaskDelayUntil(&ultimo, pdMS_TO_TICKS(DT_MS));
        xSemaphoreTake(m_camara, portMAX_DELAY);
        ciclo++;

        RTOS_LOG();
        bool btn_a = button_check(&boton_a) == 1;
        bool btn_b = button_check(&boton_b) == 1;
        bool boton = btn_a || btn_b;
        float mag = 0.0f, snr = 0.0f;
        int tono = 0;
        msg_tono_t mt;
        if (xSemaphoreTake(sem_tono, 0) == pdTRUE && xQueueReceive(q_tono, &mt, 0) == pdTRUE) {
            tono = mt.campo;
            mag = mt.mag;
            snr = mt.snr;
            printf("SYNC control took sem_tono, field=%d\n", tono);
        }

        // pitidos solo mientras se trabaja el campo B; va antes de cualquier
        // continue para que el zumbador nunca se quede prendido
        msg_zumbador_t mz = { .activo = fase == TRABAJO && campo == 2 };
        xQueueOverwrite(q_zumbador, &mz);
        if (ciclo % 10 == 5) {
            msg_tel_t tel = armar_telemetria();
            xQueueOverwrite(q_telemetria, &tel);
        }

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
                ultimo = xTaskGetTickCount();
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
                    ultimo = xTaskGetTickCount();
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
        if (fase == TRABAJO && campo == 2) {
            mz.hay_pos = true;
            mz.x = pose.x;
            mz.y = pose.y;
            xQueueOverwrite(q_zumbador, &mz);
        }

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
            msg_tel_t tel = armar_telemetria();
            mandar_can_telemetria(tel.d);     // directo: ya se tiene el mutex
            // control sigue con m_camara: can_rx no toca el SPI durante la vuelta
            printf("SYNC fast lap holds m_camara\n");
            vr_resultado_t r = vuelta_rapida_correr(&boton_a, &boton_b, &puntos_hechos);
            parar();
            tono_tomar(NULL, NULL);     // los tonos durante la vuelta se descartan
            xSemaphoreTake(sem_tono, 0);
            xQueueReset(q_tono);
            xQueueReset(q_telemetria);   // el estado de antes de la vuelta ya no sirve
            ultimo = xTaskGetTickCount();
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
                ultimo = xTaskGetTickCount();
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

static void crear(TaskFunction_t f, const char *nombre, uint32_t pila, UBaseType_t prio,
                  TaskHandle_t *h) {
    if (xTaskCreate(f, nombre, pila, NULL, prio, h) != pdPASS)
        panic("xTaskCreate failed: %s", nombre);
}

int main(void) {
    // el hardware se inicia antes del planificador, en el mismo orden de siempre
    stdio_init_all();
    sleep_ms(2000);
    LOG_WAIT_USB();

    motors_init();
    motors_set_speeds(0, 0);
    camera_init();
    zumbador_init();
#if VUELTA_RAPIDA
    vuelta_rapida_init();       // el robot debe estar quieto al prender
#endif
    armar_gris();
    armar_grafo();

    printf("FreeRTOS %s, %d core, tick %d Hz\n", tskKERNEL_VERSION_NUMBER,
           configNUMBER_OF_CORES, (int)configTICK_RATE_HZ);

    m_camara = xSemaphoreCreateMutex();
    sem_tono = xSemaphoreCreateBinary();
    q_tono = xQueueCreate(1, sizeof(msg_tono_t));
    q_zumbador = xQueueCreate(1, sizeof(msg_zumbador_t));
    q_telemetria = xQueueCreate(1, sizeof(msg_tel_t));
    if (!m_camara || !sem_tono || !q_tono || !q_zumbador || !q_telemetria)
        panic("could not create queues");

    crear(tarea_can_rx,     "can_rx",     1024, 4, &h_can);
    crear(tarea_control,    "control",    3072, 3, &h_control);   // ruta_t en la pila
    crear(tarea_zumbador,   "zumbador",   1024, 2, &h_zumbador);
    crear(tarea_telemetria, "telemetria", 1024, 2, &h_tel);
    crear(tarea_monitor,    "monitor",    1024, 1, &h_monitor);

    vTaskStartScheduler();
    panic("scheduler returned");
}
