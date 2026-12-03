// tasklog.h - Registro de tareas para la demostracion (nombre, nucleo y contexto)
//
// Solo hace algo si se compila con TASK_LOG=1 (programas *_demo). Sin eso todas
// las macros quedan vacias y los programas normales no cambian.
//
// Formato:  [TASK] <nombre> started|running core=<0|1> ctx=<thread|irqN> runs=<n>
//   runs = veces que la tarea ha entrado desde que arranco.
// Para no alterar los tiempos, cada tarea se imprime la primera vez y despues
// como maximo una vez cada TASK_LOG_PERIOD_US (las entradas siempre se cuentan).
// Dentro de una interrupcion corta no se imprime: se anota (LOG_ISR_MARK) y la
// reporta despues una tarea normal del mismo programa (LOG_ISR_REPORT).
#ifndef TASKLOG_H
#define TASKLOG_H

#ifndef TASK_LOG
#define TASK_LOG 0
#endif

#if TASK_LOG

#include <stdio.h>
#include <stdint.h>
#include "pico/stdlib.h"
#include "pico/stdio_usb.h"

#define TASK_LOG_PERIOD_US  2000000u
#define TASK_LOG_USB_MS     15000       // cuanto se espera el monitor serie

typedef struct {
    uint32_t n;
    uint64_t ultimo;
} tasklog_t;

typedef struct {
    volatile uint32_t n, core, irq;
} tasklog_isr_t;

static inline void tasklog_print(const char *nombre, const char *estado,
                                 uint core, uint irq, uint32_t n) {
    char ctx[12] = "thread";
    if (irq) snprintf(ctx, sizeof(ctx), "irq%u", irq - 16u);
    printf("[TASK] %-16s %s core=%u ctx=%s runs=%lu\n", nombre, estado, core, ctx,
           (unsigned long)n);
}

// cada sitio de llamada tiene su propio contador y solo se usa desde un nucleo
static inline void tasklog_hit(tasklog_t *t, const char *nombre) {
    uint64_t ahora = time_us_64();
    t->n++;
    if (t->n > 1 && ahora - t->ultimo < TASK_LOG_PERIOD_US) return;
    t->ultimo = ahora;
    tasklog_print(nombre, t->n == 1 ? "started" : "running", get_core_num(),
                  __get_current_exception(), t->n);
}

static inline void tasklog_isr_report(tasklog_t *t, const char *nombre,
                                      const tasklog_isr_t *i) {
    uint64_t ahora = time_us_64();
    if (i->n == 0 || (t->ultimo != 0 && ahora - t->ultimo < TASK_LOG_PERIOD_US)) return;
    tasklog_print(nombre, t->ultimo == 0 ? "started" : "running", i->core, i->irq, i->n);
    t->ultimo = ahora;
}

#define LOG_TASK(nombre) \
    do { static tasklog_t tl_; tasklog_hit(&tl_, nombre); } while (0)
#define LOG_ISR_MARK(v) \
    do { (v).n++; (v).core = get_core_num(); (v).irq = __get_current_exception(); } while (0)
#define LOG_ISR_REPORT(nombre, v) \
    do { static tasklog_t tl_; tasklog_isr_report(&tl_, nombre, &(v)); } while (0)
// espera al monitor serie para no perder los mensajes de arranque
#define LOG_WAIT_USB() \
    do { absolute_time_t lim_ = make_timeout_time_ms(TASK_LOG_USB_MS); \
         while (!stdio_usb_connected() && !time_reached(lim_)) sleep_ms(50); \
         sleep_ms(500); } while (0)

#else

#define LOG_TASK(nombre)           ((void)0)
#define LOG_ISR_MARK(v)            ((void)0)
#define LOG_ISR_REPORT(nombre, v)  ((void)0)
#define LOG_WAIT_USB()             ((void)0)

#endif
#endif
