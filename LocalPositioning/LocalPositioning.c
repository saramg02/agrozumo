#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "lwip/udp.h"
#include "lwip/pbuf.h"
#include "mcp2515.h"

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

static bool parse_lpdata(const char *json, lpdata_t *out) {
    // Only look at the first marker, after the "markers" key.
    const char *m = strstr(json, "\"markers\"");
    if (m == NULL) return false;
    return json_get_float(m, "\"x\":", &out->x_m) &&
           json_get_float(m, "\"y\":", &out->y_m) &&
           json_get_float(m, "\"angle\":", &out->angle_deg);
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
        char buf[256];
        size_t n = p->len < sizeof(buf) - 1 ? p->len : sizeof(buf) - 1;
        memcpy(buf, p->payload, n);
        buf[n] = '\0';
        pbuf_free(p);

        printf("%s\n", buf);
        lpdata_t lp;
        if (parse_lpdata(buf, &lp)) {
            lpdata = lp;
            lpdata_fresh = true;
        }
    }
}

int main(void) {
    stdio_init_all();
    sleep_ms(3000); // give the USB serial connection time to enumerate

    // --- CAN ---
    mcp2515_init();
    if (!mcp2515_set_bitrate_500kbps_8mhz()) {
        printf("MCP2515 bitrate config failed\n");
    }
    if (!mcp2515_set_mode(MCP2515_MODE_NORMAL)) {
        printf("MCP2515 failed to enter NORMAL mode\n");
    }

    // --- Wi-Fi ---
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

    absolute_time_t next_send = make_timeout_time_ms(LPDATA_PERIOD_MS);
    while (true) {
        cyw43_arch_poll();
        cyw43_arch_wait_for_work_until(make_timeout_time_ms(1));

        if (absolute_time_diff_us(get_absolute_time(), next_send) <= 0) {
            next_send = make_timeout_time_ms(LPDATA_PERIOD_MS);

            if (lpdata_fresh) {
                lpdata_fresh = false;
                lpdata_t lp = lpdata;
                can_frame_t frame = lpdata_to_frame(&lp);
                bool ok = mcp2515_send_message(&frame);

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
