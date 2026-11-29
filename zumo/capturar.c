// Parte B: captura de waypoints con la camara. No mueve los motores.
//
//   A = punto principal, en orden P14, P1, P2 ... P13
//   B = punto intermedio sobre la recta que sigue (opcional, cada ~20 cm)
//
// Cada captura imprime la linea lista para pegar en la tabla de waypoints.h.
// Para empezar de nuevo presiona Reset.
#include <stdio.h>
#include "pico/stdlib.h"
#include <pololu_zumo_2040_robot.h>
#include "camera.h"
#include "mcp2515.h"
#include "route.h"

#define NUM_CLAVE 14

// orden de captura y curva que empieza en cada punto (+ izq, - der, 0 = recta)
// la curva viene de la forma de la pista, no se mide
static const int NUMERO_P[NUM_CLAVE] = { 14, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13 };
static const float GIRO_DEG[NUM_CLAVE] = {
    0.0f, -180.0f, 0.0f, 180.0f, 0.0f, -180.0f, 0.0f,
    180.0f, 0.0f, -180.0f, 0.0f, -90.0f, 0.0f, -90.0f
};

static void imprimir_punto(float giro) {
    printf("    { %7.1ff, %7.1ff, %6.1ff, %7.1ff },", cam.x, cam.y, cam_ang_deg, giro);
}

int main(void) {
    stdio_init_all();
    sleep_ms(2000);

    camera_init();

    button boton_a = BUTTON_INIT(button_a_is_pressed);
    button boton_b = BUTTON_INIT(button_b_is_pressed);
    boton_a.debounce_us = 30000;
    boton_b.debounce_us = 30000;

    int n = 0;  // puntos principales ya capturados
    int ciclo = 0;
    printf("Waypoint capture. Put the Zumo on P14 and press A\n");

    while (true) {
        sleep_ms(10);
        ciclo++;
        camera_leer(false);
        yellow_led(cam_fresca());

        bool a = button_check(&boton_a) == 1;
        bool b = button_check(&boton_b) == 1;

        if ((a || b) && !cam_fresca()) {
            printf("No camera data, try again\n");
        } else if (a) {
            imprimir_punto(GIRO_DEG[n]);
            printf("  // P%d\n", NUMERO_P[n]);
            n++;
            if (n == NUM_CLAVE) {
                printf("Done. Paste all the lines, in this order, in waypoints.h\n");
                n = 0;
            } else if (GIRO_DEG[n - 1] == 0.0f) {
                printf("B = intermediate point on this straight, A = P%d\n", NUMERO_P[n]);
            } else {
                printf("Now P%d (A)\n", NUMERO_P[n]);
            }
        } else if (b) {
            if (n == 0 || GIRO_DEG[n - 1] != 0.0f) {
                printf("Intermediate points only on straights. Press A for P%d\n", NUMERO_P[n]);
            } else {
                imprimir_punto(0.0f);
                printf("  // P%d -> P%d\n", NUMERO_P[n - 1], NUMERO_P[n]);
            }
        }

        if (ciclo % 50 == 0) {
            printf("next P%d  cam=%s x=%.0f y=%.0f ang=%.1f\n", NUMERO_P[n],
                   cam_fresca() ? "OK" : "--", cam.x, cam.y, cam_ang_deg);
            if (!cam_fresca()) {
                // estado del chip CAN del Zumo para ver si le llega algo al bus
                printf("  can: CANSTAT=0x%02X CANINTF=0x%02X EFLG=0x%02X TEC=%u REC=%u CNF=%02X %02X %02X\n",
                       mcp2515_read_register(MCP2515_CANSTAT),
                       mcp2515_read_register(MCP2515_CANINTF),
                       mcp2515_read_register(0x2D),
                       mcp2515_read_register(0x1C),
                       mcp2515_read_register(0x1D),
                       mcp2515_read_register(MCP2515_CNF1),
                       mcp2515_read_register(MCP2515_CNF2),
                       mcp2515_read_register(MCP2515_CNF3));
            }
        }
    }
}
