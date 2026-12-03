# Zumo 2040: seguidor de waypoints con cámara

El Zumo 2040 recorre la pista usando la posición `(x, y, ángulo)` que le manda una
Pico 2W por CAN a partir de la cámara de posicionamiento local.

## Programas

| Programa | Qué hace |
|---|---|
| `zumo_parte_a` | Avanza 50 cm en +y |
| `zumo_capturar` | Imprime los waypoints para `waypoints.h` (no mueve motores) |
| `zumo_waypoints` | Vuelta completa de P14 a P14 |
| `alpha_angle` | Mide el ángulo α con los sensores de línea |
| `zumo_rapido` | Vuelta rapida con encoders y giroscopio (ver `NOTAS_zumo_rapido.md`) |
| `zumo_mision` | Espera el tono en el granero, Dijkstra al campo, rutina (A = vuelta verde, B = arcos en el gris) y regreso al granero |
| `zumo_microfono` | Prueba simple: tono 1 avanza, tono 2 retrocede |

## Compilar y cargar

1. Abrir la carpeta en VS Code con la extensión de Raspberry Pi Pico (SDK 2.3.1).
2. Compilar. Los archivos `.uf2` quedan en `build/`.
3. Conectar el Zumo en modo BOOTSEL y copiar el `.uf2` a la unidad `RPI-RP2`.

## Correr la vuelta

1. Prender la Pico y el sistema de la cámara.
2. Poner el Zumo en P14 apuntando hacia P1.
3. Prenderlo. Arranca solo y da una vuelta. Cualquier botón (A o B) lo detiene.

## Archivos

| Archivo | Contenido |
|---|---|
| `main.c` | Ciclo principal de la vuelta y de la parte A |
| `route.c`, `route.h` | Tramos, control y compensación del retraso de la cámara |
| `camera.c`, `camera.h` | Recepción de la posición por CAN |
| `mcp2515.c`, `mcp2515.h` | Controlador CAN |
| `config.h` | Velocidades y ganancias |
| `mision.h` | Graneros, nodos del grafo, esquina blanca y radios de los arcos del gris (MEDIR) |
| `dijkstra.c`, `dijkstra.h` | Camino de menor costo entre nodos |
| `main_mision.c` | Programa de la misión completa |
| `vuelta_rapida.c`, `vuelta_rapida.h` | Vuelta rápida de `main_rapido.c` como función, para el campo A (`VUELTA_RAPIDA` en `mision.h`) |
| `waypoints.h` | Tabla de waypoints y convención del ángulo |
| `pololu_zumo_2040_robot/` | Biblioteca de Pololu (ver su licencia en esa carpeta) |

## Mensaje CAN

ID `0x100`, 6 bytes little-endian: `x` (int16, mm), `y` (int16, mm),
ángulo (int16, décimas de grado). 500 kbps con cristal de 8 MHz.
