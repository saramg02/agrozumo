// Waypoints capturados con zumo_capturar sobre la pista (x, y en mm, camara)
#ifndef WAYPOINTS_H
#define WAYPOINTS_H

#include "route.h"

#define WAYPOINTS_CALIBRADOS 1

// El angulo de la camara mide: arriba (+y) = +90, o sea que ya es el angulo
// normal (0 = +x, 90 = +y, antihorario +).
// La columna "ang" de la tabla se capturo con el marcador girado 180 y no se
// usa en el recorrido.
// Si se vuelve a girar el marcador: offset = 90 - angulo leido apuntando arriba
#define CAM_ANGLE_SIGN       1.0f
#define CAM_ANGLE_OFFSET_DEG 0.0f
#define CAM_HAND             1.0f

// El primer renglon es la salida y tambien la meta (P14). Los demas van en el
// orden del recorrido. Entre dos P se pueden agregar puntos intermedios con
// giro 0 (boton B en zumo_capturar).
static const waypoint_t WAYPOINTS[] = {
    //  x_mm      y_mm     ang    giro
    { -375.0f,   159.0f,  -88.0f,    0.0f },  // P14
    { -376.0f,  1026.0f,  -88.0f, -180.0f },  // P1
    { -227.0f,  1042.0f,   94.0f,    0.0f },  // P2
    { -233.0f,   340.0f,   90.0f,  180.0f },  // P3
    {  -74.0f,   312.0f,  -89.0f,    0.0f },  // P4
    {  -74.0f,  1010.0f,  -87.0f, -180.0f },  // P5
    {   65.0f,  1033.0f,   93.0f,    0.0f },  // P6
    {   67.0f,   372.0f,   93.0f,  180.0f },  // P7
    {  234.0f,   330.0f,  -90.0f,    0.0f },  // P8
    {  240.0f,  1046.0f,  -87.0f, -180.0f },  // P9
    {  364.0f,  1056.0f,   94.0f,    0.0f },  // P10
    {  376.0f,   139.0f,   90.0f,  -90.0f },  // P11  curva de 90
    {  311.0f,    84.0f,    4.0f,    0.0f },  // P12
    { -278.0f,    81.0f,    0.0f,  -90.0f },  // P13  curva de 90
};

#define NUM_WP    ((int)(sizeof(WAYPOINTS) / sizeof(WAYPOINTS[0])))
#define WP_INICIO 0

_Static_assert(sizeof(WAYPOINTS) / sizeof(WAYPOINTS[0]) <= MAX_SEG,
               "demasiados waypoints, subir MAX_SEG en route.h");

#endif
