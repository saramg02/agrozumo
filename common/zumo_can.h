// zumo_can.h - Telemetria del Zumo hacia la Pico 2W por CAN (para el dashboard)
//
//   ID 0x300, DLC 8, cada 100 ms desde zumo_mision
//   data[0]    estado (ZT_*)
//   data[1]    bits 0-3 campo (0, 1 = A, 2 = B), bits 4-7 nivel de riego (0 = ninguno, 1..4)
//   data[2..3] error lateral int16, mm
//   data[4..5] v int16, mm/s
//   data[6..7] w int16, mrad/s
// La Pico lo manda por Wi-Fi (UDP broadcast, puerto 5001) junto con la pose y el tono.
#ifndef ZUMO_CAN_H
#define ZUMO_CAN_H

#define CAN_ID_ZUMO   0x300
#define ZUMO_DLC      8

// los primeros 6 van en el mismo orden que fase_t de main_mision.c
enum {
    ZT_WAIT, ZT_GO, ZT_WORK, ZT_RETURN, ZT_ALIGN, ZT_SETTLE,
    ZT_NO_CAMERA, ZT_OFF_TRACK, ZT_STOPPED, ZT_ALIGN_FAILED, ZT_N
};

#endif
