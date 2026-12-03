// LocalPositioning_rtos.c - LocalPositioning.c repartido en tareas de FreeRTOS
// (programa LocalPositioning_rtos, Pico 2W, SMP en los dos nucleos). El formato
// de CAN y del dashboard es el mismo; si se cambia algo en LocalPositioning.c
// hay que copiarlo aqui.
//
//   tarea         nucleo  prio  periodo        que hace
//   audio           1      3    30 ms (DMA)    filtro FIR + Goertzel
//   tcpip_thread    0      5    por paquete    recibe la pose de la camara (UDP)
//   tone_tx         0      4    por cola       manda el tono por CAN (0x200)
//   pose_tx         0      3    100 ms         manda la pose por CAN (0x100)
//   zumo_rx         0      2    5 ms           lee la telemetria del Zumo (0x300)
//   dashboard       0      2    100 ms         JSON por UDP broadcast (5001)
//   can_wd          0      1    1 s            revisa el MCP2515
//   net             0      1    5 s            conecta el Wi-Fi y luego reporta pilas
//
//   sem_audio  semaforo binario: interrupcion del DMA -> audio
//   q_tono     cola de 4: audio (nucleo 1) -> tone_tx (nucleo 0)
//   q_pose     cola de 1: tcpip_thread -> pose_tx (se queda la pose mas nueva)
//   m_can      mutex: SPI y MCP2515
//   m_datos    mutex: pose, telemetria y tono que lee el dashboard
//   ev_red     grupo de eventos: net avisa a dashboard que ya hay red
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "lwip/udp.h"
#include "lwip/pbuf.h"
#include "mcp2515.h"
// modulo del microfono (archivos en ../Microfono)
#include "config.h"
#include "detector.h"
#include "tono_can.h"
#include "../common/zumo_can.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "event_groups.h"
#include "../common/rtos_log.h"

// Replace these with the network you want the Pico W to join.
static const char *WIFI_SSID = "embedded";
static const char *WIFI_PASSWORD = "12345678";
static const uint16_t TELEMETRY_PORT = 5000;

// CAN message LPdata (Pico 2W -> Zumo)
//   ID  = 0x100, DLC = 6
//   data[0..1] x     int16, mm,   little-endian
//   data[2..3] y     int16, mm,   little-endian
//   data[4..5] angle int16, 0.1 deg, little-endian
#define CAN_ID_LPDATA      0x100
#define LPDATA_DLC         6
#define LPDATA_PERIOD_MS   100

typedef struct {
    float x_m;
    float y_m;
    float angle_deg;
} lpdata_t;

// ---------------- comunicacion entre tareas ----------------
typedef struct {
    int campo;
    double mag, snr;
} msg_tono_t;

#define EV_RED       (1u << 0)
#define NUCLEO0      (1u << 0)
#define NUCLEO1      (1u << 1)
#define DASHBOARD_PORT     5001
#define DASH_PERIOD_MS     100

static SemaphoreHandle_t sem_audio, m_can, m_datos;
static QueueHandle_t q_tono, q_pose;
static EventGroupHandle_t ev_red;

// datos compartidos para el dashboard, protegidos por m_datos
static struct {
    lpdata_t pose;
    absolute_time_t t_pose;
    bool hay_pose;
    uint8_t zumo[ZUMO_DLC];
    absolute_time_t t_zumo;
    bool hay_zumo;
    int tono_campo, tono_envios;   // se repite 3 veces por si se pierde
    double tono_mag, tono_snr;
} datos;

enum { T_AUDIO, T_TONE, T_POSE, T_ZUMO, T_DASH, T_WD, T_NET, N_TAREAS };
static TaskHandle_t tareas[N_TAREAS];

// Reads the number following `key` (e.g. "\"x\":") in a JSON line.
static bool json_get_float(const char *json, const char *key, float *out) {
    const char *p = strstr(json, key);
    if (p == NULL) return false;
    p += strlen(key);
    char *end;
    float v = strtof(p, &end);
    if (end == p) return false;
    *out = v;
    return true;
}

// ID del ArUco de NUESTRO Zumo. Los demas marcadores (otros equipos) se ignoran.
#define MARKER_ID 4

// Busca dentro de "markers":[ {...}, {...} ] el objeto cuyo id es MARKER_ID
// y saca su x, y, angle. Si nuestro marcador no esta en la linea, devuelve false.
static bool parse_lpdata(const char *json, lpdata_t *out) {
    const char *m = strstr(json, "\"markers\"");
    if (m == NULL) return false;
    const char *p = strchr(m, '[');
    if (p == NULL) return false;
    p++;

    while (*p != '\0' && *p != ']') {
        const char *ini = strchr(p, '{');
        if (ini == NULL) return false;
        const char *fin = strchr(ini, '}');
        if (fin == NULL) return false;      // linea cortada

        // copiar un objeto {...} para buscar solo dentro de el
        char obj[160];
        size_t n = (size_t)(fin - ini + 1);
        if (n >= sizeof(obj)) n = sizeof(obj) - 1;
        memcpy(obj, ini, n);
        obj[n] = '\0';

        // "id": tambien encuentra "marker_id": o "aruco_id":
        float id;
        if (json_get_float(obj, "id\":", &id) && (int)lroundf(id) == MARKER_ID) {
            return json_get_float(obj, "\"x\":", &out->x_m) &&
                   json_get_float(obj, "\"y\":", &out->y_m) &&
                   json_get_float(obj, "\"angle\":", &out->angle_deg);
        }

        p = fin + 1;
        // si despues del objeto se cierra el arreglo, ya no hay mas marcadores
        while (*p == ',' || *p == ' ') p++;
    }
    return false;
}

static can_frame_t lpdata_to_frame(const lpdata_t *lp) {
    int16_t x = (int16_t)lroundf(lp->x_m * 1000.0f);
    int16_t y = (int16_t)lroundf(lp->y_m * 1000.0f);
    int16_t a = (int16_t)lroundf(lp->angle_deg * 10.0f);

    can_frame_t f = { .id = CAN_ID_LPDATA, .dlc = LPDATA_DLC };
    f.data[0] = (uint8_t)(x & 0xFF);
    f.data[1] = (uint8_t)(((uint16_t)x) >> 8);
    f.data[2] = (uint8_t)(y & 0xFF);
    f.data[3] = (uint8_t)(((uint16_t)y) >> 8);
    f.data[4] = (uint8_t)(a & 0xFF);
    f.data[5] = (uint8_t)(((uint16_t)a) >> 8);
    return f;
}

static bool configurar_can(void) {
    bool ok = mcp2515_set_bitrate_500kbps_8mhz() && mcp2515_set_mode(MCP2515_MODE_NORMAL);
    if (ok) printf("MCP2515 OK (500 kbps, NORMAL)\n");
    return ok;
}

// ---------------- UDP: pose de la camara (corre en tcpip_thread) ----------------
static void on_udp_packet(void *arg, struct udp_pcb *pcb, struct pbuf *p,
                          const ip_addr_t *addr, u16_t port) {
    (void)arg;
    (void)pcb;
    (void)addr;
    (void)port;
    if (p == NULL) return;
    RTOS_LOG();
    static char buf[1024];   // con varios marcadores la linea es larga
    size_t n = p->len < sizeof(buf) - 1 ? p->len : sizeof(buf) - 1;
    memcpy(buf, p->payload, n);
    buf[n] = '\0';
    pbuf_free(p);

    lpdata_t lp;
    if (!parse_lpdata(buf, &lp)) return;
    xQueueOverwrite(q_pose, &lp);
    xSemaphoreTake(m_datos, portMAX_DELAY);
    datos.pose = lp;
    datos.t_pose = get_absolute_time();
    datos.hay_pose = true;
    xSemaphoreGive(m_datos);
}

// ---------------- microfono (nucleo 1) ----------------
// lo llama la interrupcion del DMA cada vez que hay un bloque de 30 ms
void adq_hook_isr(void) {
    BaseType_t despertar = pdFALSE;
    xSemaphoreGiveFromISR(sem_audio, &despertar);
    portYIELD_FROM_ISR(despertar);
}

static void tarea_audio(void *arg) {
    (void)arg;
    RTOS_LOG();
    detector_init();        // ADC + DMA; el IRQ del DMA queda en este nucleo
    // sin calibracion: se usa UMBRAL_FIJO (Microfono/config.h)
    printf("MIC ready, fixed threshold=%.1f\n", detector_umbral());

    absolute_time_t libre = get_absolute_time();
    deteccion_t d;
    while (true) {
        xSemaphoreTake(sem_audio, pdMS_TO_TICKS(100));
        if (!detector_bloque(&d)) continue;
        RTOS_LOG();
        if (d.nuevo == 0 || !time_reached(libre)) continue;

        msg_tono_t t = { d.nuevo, d.nuevo == 1 ? d.a1 : d.a2, d.snr_db };
        // no se bloquea: si la cola esta llena se descarta
        xQueueSend(q_tono, &t, 0);
        printf("TONE core%u: field=%d mag=%.1f snr=%.1f dB\n", (unsigned)get_core_num(),
               t.campo, t.mag, t.snr);
        libre = make_timeout_time_ms(ESPERA_CMD_MS);
    }
}

// ---------------- tono -> CAN ----------------
static void tarea_tone_tx(void *arg) {
    (void)arg;
    uint8_t secuencia = 0;
    msg_tono_t t;
    RTOS_LOG();
    while (true) {
        xQueueReceive(q_tono, &t, portMAX_DELAY);
        RTOS_LOG();
        can_frame_t f = tono_a_frame(t.campo, secuencia++, t.mag, t.snr);
        xSemaphoreTake(m_can, portMAX_DELAY);
        bool ok = mcp2515_send_message(&f);
        xSemaphoreGive(m_can);
        xSemaphoreTake(m_datos, portMAX_DELAY);
        datos.tono_campo = t.campo;
        datos.tono_mag = t.mag;
        datos.tono_snr = t.snr;
        datos.tono_envios = 3;
        xSemaphoreGive(m_datos);
        printf("TONE CAN TX %s field=%d seq=%u mag=%.1f snr=%.0f dB\n",
               ok ? "OK" : "FAILED", t.campo, f.data[1], t.mag, t.snr);
    }
}

// ---------------- pose -> CAN ----------------
static void tarea_pose_tx(void *arg) {
    (void)arg;
    TickType_t ultimo = xTaskGetTickCount();
    absolute_time_t proximo_log = get_absolute_time();
    while (true) {
        vTaskDelayUntil(&ultimo, pdMS_TO_TICKS(LPDATA_PERIOD_MS));
        RTOS_LOG();
        lpdata_t lp;
        if (xQueueReceive(q_pose, &lp, 0) != pdTRUE) continue;   // no hay pose nueva

        can_frame_t frame = lpdata_to_frame(&lp);
        xSemaphoreTake(m_can, portMAX_DELAY);
        bool ok = mcp2515_send_message(&frame);
        uint8_t canstat = 0, txb0 = 0, tec = 0, rec = 0, eflg = 0;
        if (!ok) {
            canstat = mcp2515_read_register(MCP2515_CANSTAT);
            txb0 = mcp2515_read_register(MCP2515_TXB0CTRL);
            tec = mcp2515_read_register(0x1C);
            rec = mcp2515_read_register(0x1D);
            eflg = mcp2515_read_register(0x2D);
        }
        xSemaphoreGive(m_can);

        // el resultado se muestra cada 2 s, no cada 100 ms
        if (!time_reached(proximo_log)) continue;
        proximo_log = make_timeout_time_ms(2000);
        printf("CAN TX %s ID=0x%03X x=%.3f m y=%.3f m angle=%.1f deg\n", ok ? "OK" : "FAILED",
               (unsigned)frame.id, lp.x_m, lp.y_m, lp.angle_deg);
        if (!ok)
            printf("  diag: CANSTAT=0x%02X TXB0CTRL=0x%02X TEC=%u REC=%u EFLG=0x%02X\n",
                   canstat, txb0, tec, rec, eflg);
    }
}

// ---------------- telemetria del Zumo ----------------
static void tarea_zumo_rx(void *arg) {
    (void)arg;
    TickType_t ultimo = xTaskGetTickCount();
    while (true) {
        vTaskDelayUntil(&ultimo, pdMS_TO_TICKS(5));
        RTOS_LOG();
        can_frame_t f;
        while (true) {
            xSemaphoreTake(m_can, portMAX_DELAY);
            bool hay = mcp2515_read_message(&f);
            xSemaphoreGive(m_can);
            if (!hay) break;
            if (f.id != CAN_ID_ZUMO || f.dlc != ZUMO_DLC || f.data[0] >= ZT_N) continue;
            xSemaphoreTake(m_datos, portMAX_DELAY);
            memcpy(datos.zumo, f.data, ZUMO_DLC);
            datos.t_zumo = get_absolute_time();
            datos.hay_zumo = true;
            xSemaphoreGive(m_datos);
        }
    }
}

// ---------------- dashboard ----------------
static void mandar_dashboard(struct udp_pcb *pcb) {
    static const char *ESTADOS[ZT_N] = { "WAIT", "GO", "WORK", "RETURN", "ALIGN", "SETTLE",
                                         "NO_CAMERA", "OFF_TRACK", "STOPPED", "ALIGN_FAILED" };
    static unsigned long seq = 0;
    char s[256];

    // copia de los datos compartidos; el JSON se arma ya sin el mutex
    xSemaphoreTake(m_datos, portMAX_DELAY);
    absolute_time_t ahora = get_absolute_time();
    lpdata_t pose = datos.pose;
    absolute_time_t t_pose = datos.t_pose, t_zumo = datos.t_zumo;
    bool hay_pose = datos.hay_pose, hay_zumo = datos.hay_zumo;
    uint8_t zumo[ZUMO_DLC];
    memcpy(zumo, datos.zumo, ZUMO_DLC);
    int tono_campo = datos.tono_campo;
    bool con_tono = datos.tono_envios > 0;
    if (con_tono) datos.tono_envios--;
    double tono_mag = datos.tono_mag, tono_snr = datos.tono_snr;
    xSemaphoreGive(m_datos);

    int n = snprintf(s, sizeof(s), "{\"seq\":%lu,\"t\":%.2f", seq++,
                     to_us_since_boot(ahora) / 1e6);

    if (hay_pose && absolute_time_diff_us(t_pose, ahora) < 500000)
        n += snprintf(s + n, sizeof(s) - n, ",\"x\":%.0f,\"y\":%.0f,\"ang\":%.1f",
                      pose.x_m * 1000.0f, pose.y_m * 1000.0f, pose.angle_deg);

    if (hay_zumo) {
        int64_t edad = absolute_time_diff_us(t_zumo, ahora);
        int estado = zumo[0], campo = zumo[1] & 0x0F, riego = zumo[1] >> 4;
        // en la vuelta rapida el Zumo no manda nada, se mantiene el ultimo estado
        bool vuelta = estado == ZT_WORK && campo == 1 && edad < 60000000;
        if (edad < 1000000 || vuelta)
            n += snprintf(s + n, sizeof(s) - n, ",\"state\":\"%s\",\"irr\":%d%s",
                          ESTADOS[estado], riego,
                          campo == 1 ? ",\"field\":\"A\"" : campo == 2 ? ",\"field\":\"B\"" : "");
        if (edad < 500000)
            n += snprintf(s + n, sizeof(s) - n, ",\"e\":%d,\"v\":%d,\"w\":%.3f",
                          (int16_t)(zumo[2] | zumo[3] << 8), (int16_t)(zumo[4] | zumo[5] << 8),
                          (int16_t)(zumo[6] | zumo[7] << 8) / 1000.0);
    }

    if (con_tono)
        n += snprintf(s + n, sizeof(s) - n, ",\"tone\":%d,\"mag\":%.1f,\"snr\":%.0f",
                      tono_campo, tono_mag, tono_snr);
    n += snprintf(s + n, sizeof(s) - n, "}");

    cyw43_arch_lwip_begin();
    struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, (u16_t)n, PBUF_RAM);
    if (p != NULL) {
        memcpy(p->payload, s, n);
        udp_sendto(pcb, p, IP_ADDR_BROADCAST, DASHBOARD_PORT);
        pbuf_free(p);
    }
    cyw43_arch_lwip_end();
}

static void tarea_dashboard(void *arg) {
    (void)arg;
    RTOS_LOG();
    xEventGroupWaitBits(ev_red, EV_RED, pdFALSE, pdTRUE, portMAX_DELAY);
    cyw43_arch_lwip_begin();
    struct udp_pcb *pcb = udp_new();
    ip_set_option(pcb, SOF_BROADCAST);
    cyw43_arch_lwip_end();

    TickType_t ultimo = xTaskGetTickCount();
    while (true) {
        vTaskDelayUntil(&ultimo, pdMS_TO_TICKS(DASH_PERIOD_MS));
        RTOS_LOG();
        mandar_dashboard(pcb);
    }
}

// ---------------- vigilancia del CAN ----------------
static void tarea_can_wd(void *arg) {
    (void)arg;
    TickType_t ultimo = xTaskGetTickCount();
    while (true) {
        vTaskDelayUntil(&ultimo, pdMS_TO_TICKS(1000));
        RTOS_LOG();
        xSemaphoreTake(m_can, portMAX_DELAY);
        uint8_t modo = mcp2515_read_register(MCP2515_CANSTAT) & MCP2515_MODE_MASK;
        if (modo != MCP2515_MODE_NORMAL || mcp2515_read_register(MCP2515_CNF2) != 0x90) {
            printf("MCP2515 lost its configuration, restarting it\n");
            mcp2515_reset();
            configurar_can();
        }
        xSemaphoreGive(m_can);
    }
}

// ---------------- red ----------------
static void tarea_net(void *arg) {
    (void)arg;
    RTOS_LOG();
    // con FreeRTOS el cyw43 se tiene que iniciar desde una tarea
    if (cyw43_arch_init()) {
        printf("Wi-Fi init failed\n");
        vTaskSuspend(NULL);
    }
    // la pila de red tambien en el nucleo 0 (el 1 es solo del audio)
    TaskHandle_t tcpip = xTaskGetHandle(TCPIP_THREAD_NAME);
    if (tcpip != NULL) vTaskCoreAffinitySet(tcpip, NUCLEO0);
    cyw43_arch_enable_sta_mode();

    while (cyw43_arch_wifi_connect_timeout_ms(WIFI_SSID, WIFI_PASSWORD,
                                              CYW43_AUTH_WPA2_AES_PSK, 30000) != 0) {
        printf("Wi-Fi connect failed, retrying...\n");
    }
    printf("Connected\n");

    // sin modo de bajo consumo, si no los broadcast llegan con segundos de retraso
    cyw43_wifi_pm(&cyw43_state, CYW43_NO_POWERSAVE_MODE);
    cyw43_arch_lwip_begin();
    struct udp_pcb *pcb = udp_new();
    udp_bind(pcb, IP_ADDR_ANY, TELEMETRY_PORT);
    udp_recv(pcb, on_udp_packet, NULL);
    cyw43_arch_lwip_end();
    xEventGroupSetBits(ev_red, EV_RED);

    TickType_t ultimo = xTaskGetTickCount();
    while (true) {
        vTaskDelayUntil(&ultimo, pdMS_TO_TICKS(5000));
        RTOS_LOG();
        printf("STACK free words:");
        for (int i = 0; i < N_TAREAS; i++)
            printf(" %s=%u", pcTaskGetName(tareas[i]),
                   (unsigned)uxTaskGetStackHighWaterMark(tareas[i]));
        printf(" heap=%u B\n", (unsigned)xPortGetFreeHeapSize());
    }
}

void vApplicationStackOverflowHook(TaskHandle_t t, char *nombre) {
    (void)t;
    panic("stack overflow in %s", nombre);
}

void vApplicationMallocFailedHook(void) {
    panic("FreeRTOS heap exhausted");
}

static void crear(int i, TaskFunction_t f, const char *nombre, uint32_t pila,
                  UBaseType_t prio, UBaseType_t nucleos) {
    if (xTaskCreate(f, nombre, pila, NULL, prio, &tareas[i]) != pdPASS)
        panic("xTaskCreate failed: %s", nombre);
    vTaskCoreAffinitySet(tareas[i], nucleos);
}

int main(void) {
    stdio_init_all();
    sleep_ms(3000); // give the USB serial connection time to enumerate

    // --- CAN ---
    // si el MCP2515 todavia no tiene corriente o no contesta, se reintenta
    // hasta 5 s; si sigue sin contestar, can_wd lo vuelve a intentar despues
    mcp2515_init();
    absolute_time_t limite_can = make_timeout_time_ms(5000);
    while (!configurar_can()) {
        printf("MCP2515 not responding, retrying...\n");
        if (time_reached(limite_can)) break;
        sleep_ms(200);
        mcp2515_reset();
    }

    printf("FreeRTOS %s, %d cores, tick %d Hz\n", tskKERNEL_VERSION_NUMBER,
           configNUMBER_OF_CORES, (int)configTICK_RATE_HZ);

    sem_audio = xSemaphoreCreateBinary();
    m_can = xSemaphoreCreateMutex();
    m_datos = xSemaphoreCreateMutex();
    q_tono = xQueueCreate(4, sizeof(msg_tono_t));
    q_pose = xQueueCreate(1, sizeof(lpdata_t));
    ev_red = xEventGroupCreate();
    if (!sem_audio || !m_can || !m_datos || !q_tono || !q_pose || !ev_red)
        panic("could not create queues");

    crear(T_AUDIO, tarea_audio,     "audio",     2048, 3, NUCLEO1);
    crear(T_TONE,  tarea_tone_tx,   "tone_tx",   1024, 4, NUCLEO0);
    crear(T_POSE,  tarea_pose_tx,   "pose_tx",   1024, 3, NUCLEO0);
    crear(T_ZUMO,  tarea_zumo_rx,   "zumo_rx",   1024, 2, NUCLEO0);
    crear(T_DASH,  tarea_dashboard, "dashboard", 1536, 2, NUCLEO0);
    crear(T_WD,    tarea_can_wd,    "can_wd",    1024, 1, NUCLEO0);
    crear(T_NET,   tarea_net,       "net",       2048, 1, NUCLEO0);

    vTaskStartScheduler();
    panic("scheduler returned");
}
