#ifndef CONTROL_GIRO_H
#define CONTROL_GIRO_H

#include <stdbool.h>

// lazo de giro con el giroscopio: lo que pide la ruta (feedforward) + PI
typedef struct {
    float integral;
} control_giro_t;

void control_giro_reset(control_giro_t *c);

// w_ref lo que pide la ruta, w_med lo que mide el giroscopio (rad/s, + izq)
// regresa el w que se le manda a las ruedas
float control_giro_paso(control_giro_t *c, float w_ref, float w_med, bool hay_giro, float dt);

#endif
