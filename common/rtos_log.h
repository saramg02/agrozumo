// rtos_log.h - Evidencia de las tareas de FreeRTOS (programas *_rtos)
//
// Cada tarea llama RTOS_LOG() en su lazo. Imprime la primera vez y despues
// como maximo una vez cada 2 s:
//   [TASK] <nombre> started|running core=<0|1> prio=<n> runs=<n>
//   runs = veces que la tarea paso por ese punto desde que arranco
#ifndef RTOS_LOG_H
#define RTOS_LOG_H

#include <stdio.h>
#include <stdint.h>
#include "pico/stdlib.h"
#include "FreeRTOS.h"
#include "task.h"

#define RTOS_LOG_PERIOD_US 2000000u

typedef struct {
    uint32_t n;
    uint64_t ultimo;
} rtos_log_t;

static inline void rtos_log_hit(rtos_log_t *l) {
    uint64_t ahora = time_us_64();
    l->n++;
    if (l->n > 1 && ahora - l->ultimo < RTOS_LOG_PERIOD_US) return;
    l->ultimo = ahora;
    printf("[TASK] %-12s %s core=%u prio=%u runs=%lu\n", pcTaskGetName(NULL),
           l->n == 1 ? "started" : "running", (unsigned)get_core_num(),
           (unsigned)uxTaskPriorityGet(NULL), (unsigned long)l->n);
}

// un contador por sitio de llamada (cada sitio lo usa una sola tarea)
#define RTOS_LOG() do { static rtos_log_t rl_; rtos_log_hit(&rl_); } while (0)

#endif
