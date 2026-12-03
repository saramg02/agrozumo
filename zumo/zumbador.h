// zumbador.h - Pitidos por zona de gris en el campo B (programa zumo_mision)
// Zona 1 (claro) = 1 pitido ... zona 4 (oscuro) = 4 pitidos.
// Nada bloquea: zumbador_paso() se llama en cada vuelta del lazo de control.
#ifndef ZUMBADOR_H
#define ZUMBADOR_H

#include <stdbool.h>

void zumbador_init(void);

// activo = false: calla el zumbador y olvida la zona
void zumbador_paso(bool activo);

// posicion actual (mm, marco de la camara). Solo llamar dentro del campo B.
void zumbador_posicion(float x, float y);

// nivel de riego actual, 1 (claro) a 4 (oscuro); 0 si no esta en el campo B
int zumbador_zona(void);

#endif
