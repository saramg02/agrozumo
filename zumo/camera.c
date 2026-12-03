#include <stdio.h>
#include <math.h>
#include <pololu_zumo_2040_robot.h>
#include "camera.h"
#include "mcp2515.h"
#include "config.h"
#include "waypoints.h"

// LPdata CAN message (Pico 2W -> Zumo)
#define CAN_ID_LPDATA  0x100
#define LPDATA_DLC     6

// Mensaje del tono (Pico 2W -> Zumo), formato en Microfono/tono_can.h
#define CAN_ID_TONO    0x200
#define TONO_DLC       6

pose_t cam;
float cam_ang_deg;
absolute_time_t cam_t;

static bool cam_ok = false;
static int rechazos = 0;

// ultimo tono recibido y todavia no tomado por el programa
static int tono_campo = 0;
static float tono_mag = 0.0f, tono_snr = 0.0f;
static int tono_ultima_seq = -1;

// guarda el tono si el checksum esta bien y no es repetido
static void guardar_tono(const can_frame_t *f) {
    uint8_t chk = f->data[0] ^ f->data[1] ^ f->data[2] ^ f->data[3] ^ f->data[4];
    if (chk != f->data[5]) {
        printf("Tone frame with bad checksum, ignored\n");
        return;
    }
    if (f->data[1] == tono_ultima_seq) return;   // repetido
    tono_ultima_seq = f->data[1];
    tono_campo = f->data[0];
    tono_mag = (uint16_t)(f->data[2] | (f->data[3] << 8)) / 10.0f;
    tono_snr = (int8_t)f->data[4];
}

int tono_tomar(float *mag, float *snr) {
    int c = tono_campo;
    if (c != 0) {
        if (mag) *mag = tono_mag;
        if (snr) *snr = tono_snr;
    }
    tono_campo = 0;
    return c;
}

static bool configurar_can(void) {
    return mcp2515_set_bitrate_500kbps_8mhz() && mcp2515_set_mode(MCP2515_MODE_NORMAL);
}

// si el chip se reinicio (falso contacto, caida de voltaje) queda en modo
// configuracion y ya no recibe nada, aqui se vuelve a configurar
static void revisar_can(void) {
    static absolute_time_t proxima;
    if (cam_fresca() || !time_reached(proxima)) return;
    proxima = make_timeout_time_ms(500);

    uint8_t modo = mcp2515_read_register(MCP2515_CANSTAT) & MCP2515_MODE_MASK;
    if (modo != MCP2515_MODE_NORMAL || mcp2515_read_register(MCP2515_CNF2) != 0x90) {
        printf("MCP2515 lost its configuration, restarting it\n");
        mcp2515_reset();
        configurar_can();
    }
}

void camera_init(void) {
    mcp2515_init();
    bool led = false;
    while (!configurar_can()) {
        printf("MCP2515 not responding\n");
        led = !led;
        yellow_led(led);   // parpadeo rapido = el chip CAN no responde
        sleep_ms(100);
        mcp2515_reset();
    }
    yellow_led(false);
}

bool cam_fresca(void) {
    return cam_ok && absolute_time_diff_us(cam_t, get_absolute_time()) < TIMEOUT_CAM_MS * 1000;
}

void camera_leer(bool corriendo) {
    can_frame_t f;
    while (mcp2515_read_message(&f)) {
        if (f.id == CAN_ID_TONO && f.dlc == TONO_DLC) {
            guardar_tono(&f);
            continue;
        }
        if (f.id != CAN_ID_LPDATA || f.dlc != LPDATA_DLC) continue;
        int16_t x = (int16_t)(f.data[0] | (f.data[1] << 8));
        int16_t y = (int16_t)(f.data[2] | (f.data[3] << 8));
        int16_t a = (int16_t)(f.data[4] | (f.data[5] << 8));

        // descarta brincos raros, pero si se repiten 3 veces se aceptan
        if (corriendo && cam_fresca() &&
            hypotf(x - cam.x, y - cam.y) > SALTO_MAX_MM && rechazos < 3) {
            rechazos++;
            continue;
        }
        rechazos = 0;
        cam_ang_deg = a / 10.0f;
        cam.x = x;
        cam.y = y;
        cam.th = wrap_pi((CAM_ANGLE_SIGN * cam_ang_deg + CAM_ANGLE_OFFSET_DEG) * DEG2RAD);
        cam_t = get_absolute_time();
        cam_ok = true;
    }
    revisar_can();
}
