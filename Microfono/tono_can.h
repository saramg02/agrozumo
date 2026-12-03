// tono_can.h - Mensaje CAN del tono (Pico 2W -> Zumo), REQ-COM-06 y REQ-COM-07
//
//   ID 0x200, DLC 6
//   data[0] campo          1 = 900 Hz (campo A), 2 = 1200 Hz (campo B)
//   data[1] secuencia      sube 1 en cada comando (0..255), el Zumo ignora repetidos
//   data[2] magnitud lo    amplitud de Goertzel x10, uint16 little-endian
//   data[3] magnitud hi
//   data[4] snr_db         int8, SNR estimada en dB (confianza)
//   data[5] checksum       XOR de data[0..4] (ademas del CRC que ya trae el CAN)
//
// El Zumo usa el mismo formato en zumo/camera.c y zumo/main_microfono.c
#ifndef TONO_CAN_H
#define TONO_CAN_H

#include <stdint.h>
#include <math.h>
#include "mcp2515.h"
#include "config.h"

static inline can_frame_t tono_a_frame(int campo, uint8_t seq, double magnitud, double snr_db) {
    double m = magnitud * 10.0;
    if (m < 0) m = 0;
    if (m > 65535) m = 65535;
    double s = snr_db;
    if (s < -128) s = -128;
    if (s > 127) s = 127;
    uint16_t mag = (uint16_t)m;

    can_frame_t f = { .id = CAN_ID_CAMPO, .dlc = CAMPO_DLC };
    f.data[0] = (uint8_t)campo;
    f.data[1] = seq;
    f.data[2] = (uint8_t)(mag & 0xFF);
    f.data[3] = (uint8_t)(mag >> 8);
    f.data[4] = (uint8_t)(int8_t)lround(s);
    f.data[5] = f.data[0] ^ f.data[1] ^ f.data[2] ^ f.data[3] ^ f.data[4];
    return f;
}

#endif
