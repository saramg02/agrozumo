#ifndef CAMERA_H
#define CAMERA_H

#include <stdbool.h>
#include "pico/stdlib.h"
#include "route.h"

// ultima lectura aceptada de la camara (llega por CAN desde la Pico 2W)
extern pose_t cam;          // x, y en mm, th en rad ya en el marco de la camara
extern float cam_ang_deg;   // angulo crudo de la camara en grados
extern absolute_time_t cam_t;

// inicia el MCP2515 y espera hasta que responda
void camera_init(void);

// lee los mensajes CAN pendientes; corriendo = true activa el filtro de brincos
void camera_leer(bool corriendo);

// true si la ultima lectura es reciente
bool cam_fresca(void);

#endif
