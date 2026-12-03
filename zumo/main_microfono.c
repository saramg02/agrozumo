// main_microfono.c - El Zumo recibe el campo por CAN y se mueve (REQ-AUD-10)
//
// La Pico 2W detecta el tono y manda: ID 0x200, DLC 6 (formato en Microfono/tono_can.h)
//   data[0] = campo, data[1] = secuencia, data[2..3] = magnitud x10, data[4] = SNR dB,
//   data[5] = checksum (XOR de data[0..4])
//   campo 1 (900 Hz)  -> el Zumo avanza hacia adelante
//   campo 2 (1200 Hz) -> el Zumo avanza hacia atras (la otra direccion)
// Se mueve TIEMPO_MOVER_MS y se para. Mientras se mueve ignora comandos nuevos.
// Boton A o B = paro.
#include <stdio.h>
#include "pico/stdlib.h"
#include <pololu_zumo_2040_robot.h>
#include "mcp2515.h"

#define CAN_ID_CAMPO     0x200   // igual que en Microfono/config.h
#define CAMPO_DLC        6
#define VEL_MOTOR        2000    // unidades de motor (-6000 a 6000)
#define TIEMPO_MOVER_MS  2000
#define DT_MS            10

// ojo: el CAN usa GP0-GP3, por eso no se usa la pantalla, los LEDs RGB ni el boton C

static bool configurar_can(void) {
    return mcp2515_set_bitrate_500kbps_8mhz() && mcp2515_set_mode(MCP2515_MODE_NORMAL);
}

int main(void) {
    stdio_init_all();
    sleep_ms(2000);

    motors_init();
    motors_set_speeds(0, 0);

    // CAN: parpadeo rapido del LED amarillo = el MCP2515 no responde
    mcp2515_init();
    bool led = false;
    while (!configurar_can()) {
        printf("MCP2515 not responding\n");
        led = !led;
        yellow_led(led);
        sleep_ms(100);
        mcp2515_reset();
    }
    yellow_led(false);

    button boton_a = BUTTON_INIT(button_a_is_pressed);
    button boton_b = BUTTON_INIT(button_b_is_pressed);
    boton_a.debounce_us = 30000;
    boton_b.debounce_us = 30000;

    bool moviendo = false;
    absolute_time_t fin = get_absolute_time();
    absolute_time_t revisar = make_timeout_time_ms(500);

    printf("Ready. Waiting for field command over CAN (ID 0x%03X)\n", CAN_ID_CAMPO);

    absolute_time_t siguiente = get_absolute_time();
    while (true) {
        siguiente = delayed_by_ms(siguiente, DT_MS);
        sleep_until(siguiente);

        // paro con boton A o B
        if (button_check(&boton_a) == 1 || button_check(&boton_b) == 1) {
            motors_set_speeds(0, 0);
            yellow_led(false);
            if (moviendo) printf("Stopped by user\n");
            moviendo = false;
        }

        // leer los mensajes CAN pendientes
        can_frame_t f;
        while (mcp2515_read_message(&f)) {
            if (f.id != CAN_ID_CAMPO || f.dlc != CAMPO_DLC) continue;
            uint8_t chk = f.data[0] ^ f.data[1] ^ f.data[2] ^ f.data[3] ^ f.data[4];
            if (chk != f.data[5]) {
                printf("Bad checksum, ignored\n");
                continue;
            }
            int campo = f.data[0];
            printf("Tone frame: field=%d seq=%u mag=%.1f snr=%d dB\n", campo, f.data[1],
                   (f.data[2] | (f.data[3] << 8)) / 10.0, (int8_t)f.data[4]);
            if (moviendo) {
                printf("Field %d received while moving, ignored\n", campo);
                continue;
            }
            if (campo == 1) {
                motors_set_speeds(VEL_MOTOR, VEL_MOTOR);     // adelante
            } else if (campo == 2) {
                motors_set_speeds(-VEL_MOTOR, -VEL_MOTOR);   // atras
            } else {
                printf("Unknown field %d\n", campo);
                continue;
            }
            moviendo = true;
            yellow_led(true);
            fin = make_timeout_time_ms(TIEMPO_MOVER_MS);
            printf("Field %d: moving %s\n", campo, campo == 1 ? "forward" : "backward");
        }

        // se para al terminar el tiempo
        if (moviendo && time_reached(fin)) {
            motors_set_speeds(0, 0);
            yellow_led(false);
            moviendo = false;
            printf("Done, waiting for next command\n");
        }

        // si el MCP2515 se reinicio (caida de voltaje al arrancar motores), reconfigurarlo
        if (time_reached(revisar)) {
            revisar = make_timeout_time_ms(500);
            uint8_t modo = mcp2515_read_register(MCP2515_CANSTAT) & MCP2515_MODE_MASK;
            if (modo != MCP2515_MODE_NORMAL || mcp2515_read_register(MCP2515_CNF2) != 0x90) {
                printf("MCP2515 lost its configuration, restarting it\n");
                mcp2515_reset();
                configurar_can();
            }
        }
    }
}
