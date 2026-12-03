#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "lwip/udp.h"
#include "lwip/pbuf.h"
#include "pico/multicore.h"
#include "mcp2515.h"
// modulo del microfono (archivos en ../Microfono)
#include "config.h"
#include "detector.h"
#include "tono_can.h"
#include "../common/tasklog.h"
#include "../common/zumo_can.h"
#if TASK_LOG
extern tasklog_isr_t tl_mic_dma;   // Microfono/adquisicion.c
#endif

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

// Written by the UDP callback, read by the main loop (single core, polled).
static volatile bool lpdata_fresh = false;
static lpdata_t lpdata;
// ultima pose para el dashboard
static lpdata_t pose_dash;
static absolute_time_t t_pose;
static bool hay_pose = false;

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

// Assumes each telemetry line fits in a single pbuf (true for the JSON
// lines this listens for); a larger/fragmented UDP payload would need
// pbuf_copy_partial() over the whole pbuf chain instead of one segment.
static void on_udp_packet(void *arg, struct udp_pcb *pcb, struct pbuf *p,
                          const ip_addr_t *addr, u16_t port) {
    (void)arg;
    (void)pcb;
    (void)addr;
    (void)port;
    if (p != NULL) {
        LOG_TASK("udp_camera_rx");
        static char buf[1024];   // con varios marcadores la linea es larga
        size_t n = p->len < sizeof(buf) - 1 ? p->len : sizeof(buf) - 1;
        memcpy(buf, p->payload, n);
        buf[n] = '\0';
        pbuf_free(p);

#if !TASK_LOG
        printf("%s\n", buf);      // en la demo se omite para ver solo las tareas
#endif
        lpdata_t lp;
        if (parse_lpdata(buf, &lp)) {
            lpdata = lp;
            lpdata_fresh = true;
            pose_dash = lp;
            t_pose = get_absolute_time();
            hay_pose = true;
        }
    }
}

// ---------------- Telemetria al dashboard ----------------
// Cada 100 ms manda por UDP broadcast (puerto 5001) un JSON con la pose de la
// camara, lo que reporta el Zumo por CAN (ID 0x300) y el ultimo tono.
#define DASHBOARD_PORT     5001
#define DASH_PERIOD_MS     100

static absolute_time_t t_zumo;
static bool hay_zumo = false;
static uint8_t zumo[ZUMO_DLC];
static int tono_campo = 0, tono_envios = 0;   // se repite 3 veces por si se pierde
static double tono_mag = 0.0, tono_snr = 0.0;

static void revisar_zumo(void) {
    can_frame_t f;
    while (mcp2515_read_message(&f)) {
        if (f.id != CAN_ID_ZUMO || f.dlc != ZUMO_DLC || f.data[0] >= ZT_N) continue;
        memcpy(zumo, f.data, ZUMO_DLC);
        t_zumo = get_absolute_time();
        hay_zumo = true;
    }
}

static void mandar_dashboard(struct udp_pcb *pcb) {
    static const char *ESTADOS[ZT_N] = { "WAIT", "GO", "WORK", "RETURN", "ALIGN", "SETTLE",
                                         "NO_CAMERA", "OFF_TRACK", "STOPPED", "ALIGN_FAILED" };
    static unsigned long seq = 0;
    char s[256];
    absolute_time_t ahora = get_absolute_time();
    int n = snprintf(s, sizeof(s), "{\"seq\":%lu,\"t\":%.2f", seq++,
                     to_us_since_boot(ahora) / 1e6);

    if (hay_pose && absolute_time_diff_us(t_pose, ahora) < 500000)
        n += snprintf(s + n, sizeof(s) - n, ",\"x\":%.0f,\"y\":%.0f,\"ang\":%.1f",
                      pose_dash.x_m * 1000.0f, pose_dash.y_m * 1000.0f, pose_dash.angle_deg);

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

    if (tono_envios > 0) {
        tono_envios--;
        n += snprintf(s + n, sizeof(s) - n, ",\"tone\":%d,\"mag\":%.1f,\"snr\":%.0f",
                      tono_campo, tono_mag, tono_snr);
    }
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

// ---------------- CAN ----------------
static bool configurar_can(void) {
    bool ok = mcp2515_set_bitrate_500kbps_8mhz() && mcp2515_set_mode(MCP2515_MODE_NORMAL);
    if (ok) printf("MCP2515 OK (500 kbps, NORMAL)\n");
    return ok;
}

// Cada segundo revisa que el MCP2515 siga configurado. Si se reinicio (caida de
// voltaje, se prendio despues que la Pico), lo vuelve a configurar.
static void revisar_can(void) {
    static absolute_time_t proxima;
    if (!time_reached(proxima)) return;
    proxima = make_timeout_time_ms(1000);
    LOG_TASK("can_watchdog");
    uint8_t modo = mcp2515_read_register(MCP2515_CANSTAT) & MCP2515_MODE_MASK;
    if (modo != MCP2515_MODE_NORMAL || mcp2515_read_register(MCP2515_CNF2) != 0x90) {
        printf("MCP2515 lost its configuration, restarting it\n");
        mcp2515_reset();
        configurar_can();
    }
}

// ---------------- Nucleo 1: microfono ----------------
// Detecta el tono (filtro FIR + Goertzel) y se lo pasa al nucleo 0 por la FIFO.
// Mensaje de 32 bits: bits 0-7 campo, 8-15 snr_db (int8), 16-31 magnitud x10.
// El nucleo 1 nunca toca el SPI del CAN: solo el nucleo 0 manda mensajes.
static void nucleo1_audio(void) {
    LOG_TASK("audio_core1");
    detector_init();        // ADC + DMA; el IRQ del DMA queda en este nucleo
    // sin calibracion: se usa UMBRAL_FIJO (Microfono/config.h)
    printf("MIC ready, fixed threshold=%.1f\n", detector_umbral());

    absolute_time_t libre = get_absolute_time();
    deteccion_t d;
    while (true) {
        if (!detector_bloque(&d)) continue;
        LOG_TASK("mic_dsp");
        LOG_ISR_REPORT("mic_dma_isr", tl_mic_dma);
        if (d.nuevo == 0 || !time_reached(libre)) continue;

        double a = d.nuevo == 1 ? d.a1 : d.a2;
        double m = a * 10.0 > 65535.0 ? 65535.0 : a * 10.0;
        double s = d.snr_db > 127.0 ? 127.0 : (d.snr_db < -128.0 ? -128.0 : d.snr_db);
        uint32_t msg = (uint32_t)d.nuevo
                     | ((uint32_t)(uint8_t)(int8_t)lround(s) << 8)
                     | ((uint32_t)(uint16_t)m << 16);
        LOG_TASK("tone_detected");
        // no se bloquea: si la FIFO esta llena se descarta
        if (multicore_fifo_wready()) multicore_fifo_push_blocking(msg);
        printf("TONE core1: field=%d mag=%.1f snr=%.1f dB\n", d.nuevo, a, d.snr_db);
        libre = make_timeout_time_ms(ESPERA_CMD_MS);
    }
}

// Nucleo 0: saca de la FIFO los tonos del nucleo 1 y los manda por CAN (ID 0x200)
static void revisar_tonos(void) {
    static uint8_t secuencia = 0;
    while (multicore_fifo_rvalid()) {
        uint32_t msg = multicore_fifo_pop_blocking();
        LOG_TASK("tone_can_tx");
        int campo = (int)(msg & 0xFF);
        double snr = (double)(int8_t)((msg >> 8) & 0xFF);
        double mag = (double)((msg >> 16) & 0xFFFF) / 10.0;
        can_frame_t f = tono_a_frame(campo, secuencia++, mag, snr);
        bool ok = mcp2515_send_message(&f);
        tono_campo = campo;
        tono_mag = mag;
        tono_snr = snr;
        tono_envios = 3;
        printf("TONE CAN TX %s field=%d seq=%u mag=%.1f snr=%.0f dB\n",
               ok ? "OK" : "FAILED", campo, f.data[1], mag, snr);
    }
}

int main(void) {
    stdio_init_all();
    sleep_ms(3000); // give the USB serial connection time to enumerate
    LOG_WAIT_USB();
    LOG_TASK("boot_main");

    // --- CAN ---
    // si el MCP2515 todavia no tiene corriente o no contesta, se reintenta
    // hasta 5 s; si sigue sin contestar, revisar_can() lo vuelve a intentar despues
    mcp2515_init();
    absolute_time_t limite_can = make_timeout_time_ms(5000);
    while (!configurar_can()) {
        printf("MCP2515 not responding, retrying...\n");
        if (time_reached(limite_can)) break;
        sleep_ms(200);
        mcp2515_reset();
    }

    // --- Microfono en el nucleo 1 ---
    multicore_launch_core1(nucleo1_audio);

    // --- Wi-Fi ---
    LOG_TASK("wifi_connect");
    if (cyw43_arch_init()) {
        printf("Wi-Fi init failed\n");
        return -1;
    }
    cyw43_arch_enable_sta_mode();

    while (cyw43_arch_wifi_connect_timeout_ms(WIFI_SSID, WIFI_PASSWORD,
                                              CYW43_AUTH_WPA2_AES_PSK, 30000) != 0) {
        printf("Wi-Fi connect failed, retrying...\n");
    }
    printf("Connected\n");

    // Equivalent of Arduino's WiFi.noLowPowerMode(): without this, the
    // radio buffers broadcast packets until periodic wake-ups instead of
    // receiving them promptly, causing multi-second delays.
    cyw43_wifi_pm(&cyw43_state, CYW43_NO_POWERSAVE_MODE);
    struct udp_pcb *pcb = udp_new();
    udp_bind(pcb, IP_ADDR_ANY, TELEMETRY_PORT);
    udp_recv(pcb, on_udp_packet, NULL);
    struct udp_pcb *pcb_dash = udp_new();
    ip_set_option(pcb_dash, SOF_BROADCAST);
    absolute_time_t next_dash = make_timeout_time_ms(DASH_PERIOD_MS);

    absolute_time_t next_send = make_timeout_time_ms(LPDATA_PERIOD_MS);
    while (true) {
        LOG_TASK("main_loop");
        cyw43_arch_poll();
        cyw43_arch_wait_for_work_until(make_timeout_time_ms(1));
        revisar_tonos();
        revisar_zumo();
        revisar_can();
        if (time_reached(next_dash)) {
            next_dash = make_timeout_time_ms(DASH_PERIOD_MS);
            mandar_dashboard(pcb_dash);
        }

        if (absolute_time_diff_us(get_absolute_time(), next_send) <= 0) {
            next_send = make_timeout_time_ms(LPDATA_PERIOD_MS);

            if (lpdata_fresh) {
                lpdata_fresh = false;
                LOG_TASK("pose_can_tx");
                lpdata_t lp = lpdata;
                can_frame_t frame = lpdata_to_frame(&lp);
                bool ok = mcp2515_send_message(&frame);
#if TASK_LOG
                // en la demo el resultado del envio se muestra cada 2 s, no cada 100 ms
                static absolute_time_t proximo_log;
                if (!time_reached(proximo_log)) continue;
                proximo_log = make_timeout_time_ms(2000);
#endif

                printf("LPdata x=%.3f m y=%.3f m angle=%.1f deg\n", lp.x_m, lp.y_m, lp.angle_deg);
                printf("CAN TX %s ID=0x%03X DLC=%d Data=", ok ? "OK" : "FAILED",
                       (unsigned)frame.id, frame.dlc);
                for (int i = 0; i < frame.dlc; i++) printf("%02X ", frame.data[i]);
                printf("(x=%d y=%d ang=%d)\n",
                       (int16_t)(frame.data[0] | frame.data[1] << 8),
                       (int16_t)(frame.data[2] | frame.data[3] << 8),
                       (int16_t)(frame.data[4] | frame.data[5] << 8));
                if (!ok) {
                    // TEC=0 and TXREQ stuck -> controller never starts (bus not idle /
                    // transceiver not driving); TEC rising to 0x80 -> frames sent, no ACK.
                    printf("  diag: CANSTAT=0x%02X TXB0CTRL=0x%02X TEC=%u REC=%u EFLG=0x%02X CNF=%02X %02X %02X\n",
                           mcp2515_read_register(MCP2515_CANSTAT),
                           mcp2515_read_register(MCP2515_TXB0CTRL),
                           mcp2515_read_register(0x1C), // TEC
                           mcp2515_read_register(0x1D), // REC
                           mcp2515_read_register(0x2D), // EFLG
                           mcp2515_read_register(MCP2515_CNF1),
                           mcp2515_read_register(MCP2515_CNF2),
                           mcp2515_read_register(MCP2515_CNF3));
                }
            }
        }
    }
}