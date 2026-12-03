// adquisicion.c - Muestreo determinista (igual que en el Avance 1)
//
// El ADC corre en modo "free-running" con su propio divisor de reloj: una
// muestra cada 125 us exactos sin intervencion del CPU. El DMA copia cada
// muestra a un bufer en RAM. Hay dos buferes (ping-pong): mientras el DMA
// llena uno, el programa procesa el otro.
#include "adquisicion.h"
#include "config.h"
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "hardware/dma.h"
#include "hardware/irq.h"

static uint16_t buf[2][N_BLOQUE];
static volatile int buf_lleno = -1;     // bufer listo (-1 = ninguno)
static volatile int buf_actual = 0;     // bufer que el DMA esta llenando
static volatile uint32_t n_perdidos = 0;
static int dma_chan;
#include "../common/tasklog.h"
#if TASK_LOG
tasklog_isr_t tl_mic_dma;              // lo reporta el nucleo que detecta
#endif

#ifdef ADQ_HOOK_ISR
void adq_hook_isr(void);                // LocalPositioning_rtos: despierta la tarea
#endif

static void dma_irq_handler(void) {
    LOG_ISR_MARK(tl_mic_dma);
    dma_hw->ints0 = 1u << dma_chan;     // limpiar bandera de IRQ
    // rearrancar el DMA en el otro bufer de inmediato
    int terminado = buf_actual;
    buf_actual ^= 1;
    dma_channel_set_write_addr(dma_chan, buf[buf_actual], true);
    if (buf_lleno != -1) n_perdidos++;  // el main no leyo el anterior
    buf_lleno = terminado;
#ifdef ADQ_HOOK_ISR
    adq_hook_isr();
#endif
}

void adq_iniciar(void) {
    // ---- ADC ----
    adc_init();
    adc_gpio_init(MIC_GPIO);
    adc_select_input(MIC_ADC_INPUT);
    adc_fifo_setup(true, true, 1, false, false);  // FIFO + DREQ, 12 bits
    adc_set_clkdiv(ADC_CLKDIV);                   // 48 MHz / 6000 = 8000 Hz

    // ---- DMA ----
    dma_chan = dma_claim_unused_channel(true);
    dma_channel_config c = dma_channel_get_default_config(dma_chan);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_16);
    channel_config_set_read_increment(&c, false);
    channel_config_set_write_increment(&c, true);
    channel_config_set_dreq(&c, DREQ_ADC);
    dma_channel_configure(dma_chan, &c, buf[0], &adc_hw->fifo, N_BLOQUE, false);

    dma_channel_set_irq0_enabled(dma_chan, true);
    irq_set_exclusive_handler(DMA_IRQ_0, dma_irq_handler);
    irq_set_enabled(DMA_IRQ_0, true);

    // ---- arrancar ----
    adc_fifo_drain();
    dma_channel_start(dma_chan);
    adc_run(true);
}

bool adq_bloque_listo(uint16_t *destino) {
    int idx = buf_lleno;
    if (idx < 0) return false;
    memcpy(destino, buf[idx], sizeof(buf[0]));
    buf_lleno = -1;
    return true;
}

uint32_t adq_bloques_perdidos(void) {
    return n_perdidos;
}
