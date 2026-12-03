#include <math.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/irq.h"
#include "sensores.h"
#include "config_rapido.h"
#include "../common/tasklog.h"
#if TASK_LOG
tasklog_isr_t tl_encoder;     // lo reporta main_mision.c
#endif

// ---- registros del LSM6DSO ----
#define REG_WHO_AM_I   0x0F
#define REG_CTRL1_XL   0x10
#define REG_CTRL2_G    0x11
#define REG_CTRL3_C    0x12
#define REG_OUTZ_L_G   0x26
#define WHO_AM_I_VAL   0x6C   // igual en el DSO y el DSOX

// 1000 dps -> 35 mdps por cuenta
#define DPS_POR_CUENTA 0.035f
#define RAD_POR_CUENTA (DPS_POR_CUENTA * 3.14159265f / 180.0f)

#define I2C_TIMEOUT_US 400

static volatile int32_t cuenta_izq, cuenta_der;
static volatile uint8_t estado_izq, estado_der;

static bool giro_listo = false;
static float bias = 0.0f;     // en cuentas crudas
static int fallas_i2c = 0;

// tabla de cuadratura: [anterior << 2 | actual] -> -1, 0, +1
static const int8_t TABLA_QEI[16] = {
     0, -1, +1,  0,
    +1,  0,  0, -1,
    -1,  0,  0, +1,
     0, +1, -1,  0,
};

#define MASCARA_ENC ((1u << ENC_IZQ_A) | (1u << ENC_IZQ_B) | (1u << ENC_DER_A) | (1u << ENC_DER_B))

static inline uint8_t leer_ab(uint32_t pines, uint a, uint b) {
    return (uint8_t)((((pines >> a) & 1u) << 1) | ((pines >> b) & 1u));
}

// se llama en cada flanco de cualquiera de los 4 pines.
// primero se limpian los flancos y luego se leen los pines, asi si llega otro
// flanco en medio vuelve a entrar y no se pierde la cuenta
static void isr_encoders(void) {
    LOG_ISR_MARK(tl_encoder);
    gpio_acknowledge_irq(ENC_IZQ_A, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL);
    gpio_acknowledge_irq(ENC_IZQ_B, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL);
    gpio_acknowledge_irq(ENC_DER_A, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL);
    gpio_acknowledge_irq(ENC_DER_B, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL);

    uint32_t pines = gpio_get_all();

    uint8_t s = leer_ab(pines, ENC_IZQ_A, ENC_IZQ_B);
    cuenta_izq += TABLA_QEI[(estado_izq << 2) | s];
    estado_izq = s;

    s = leer_ab(pines, ENC_DER_A, ENC_DER_B);
    cuenta_der += TABLA_QEI[(estado_der << 2) | s];
    estado_der = s;
}

static void encoders_init(void) {
    const uint pines[4] = { ENC_IZQ_A, ENC_IZQ_B, ENC_DER_A, ENC_DER_B };
    for (int i = 0; i < 4; i++) {
        gpio_init(pines[i]);
        gpio_set_dir(pines[i], GPIO_IN);
        gpio_pull_up(pines[i]);
    }
    sleep_us(50);
    uint32_t p = gpio_get_all();
    estado_izq = leer_ab(p, ENC_IZQ_A, ENC_IZQ_B);
    estado_der = leer_ab(p, ENC_DER_A, ENC_DER_B);

    gpio_add_raw_irq_handler_masked(MASCARA_ENC, isr_encoders);
    for (int i = 0; i < 4; i++)
        gpio_set_irq_enabled(pines[i], GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true);
    irq_set_enabled(IO_IRQ_BANK0, true);
}

int32_t enc_izq(void) { return ENC_SIGNO_IZQ * cuenta_izq; }
int32_t enc_der(void) { return ENC_SIGNO_DER * cuenta_der; }

static bool escribir_reg(uint8_t reg, uint8_t val) {
    uint8_t b[2] = { reg, val };
    return i2c_write_timeout_us(i2c0, IMU_ADDR, b, 2, false, I2C_TIMEOUT_US) == 2;
}

static bool leer_regs(uint8_t reg, uint8_t *dst, int n) {
    if (i2c_write_timeout_us(i2c0, IMU_ADDR, &reg, 1, true, I2C_TIMEOUT_US) != 1) return false;
    return i2c_read_timeout_us(i2c0, IMU_ADDR, dst, n, false, I2C_TIMEOUT_US) == n;
}

static bool imu_init(void) {
    i2c_init(i2c0, 1000 * 1000);   // el LSM6DSO aguanta fast mode plus
    gpio_set_function(IMU_SDA, GPIO_FUNC_I2C);
    gpio_set_function(IMU_SCL, GPIO_FUNC_I2C);

    uint8_t quien = 0;
    if (!leer_regs(REG_WHO_AM_I, &quien, 1) || quien != WHO_AM_I_VAL) return false;
    // BDU + autoincremento, acelerometro apagado, giro a 1.66 kHz y 1000 dps
    return escribir_reg(REG_CTRL3_C, 0x44) &&
           escribir_reg(REG_CTRL1_XL, 0x00) &&
           escribir_reg(REG_CTRL2_G, 0x88);
}

bool sensores_init(void) {
    encoders_init();
    giro_listo = imu_init();
    return giro_listo;
}

bool imu_ok(void) { return giro_listo; }

// lectura cruda del eje z, false si fallo el i2c
static bool giro_crudo(int16_t *z) {
    uint8_t b[2];
    if (!leer_regs(REG_OUTZ_L_G, b, 2)) return false;
    *z = (int16_t)(b[0] | (b[1] << 8));
    return true;
}

float giro_z(void) {
    if (!giro_listo) return 0.0f;
    int16_t z;
    if (!giro_crudo(&z)) {
        // si falla muchas veces seguidas mejor se usan los encoders
        if (++fallas_i2c > 20) giro_listo = false;
        return 0.0f;
    }
    fallas_i2c = 0;
    return GIRO_SIGNO * ((float)z - bias) * RAD_POR_CUENTA;
}

void giro_calibrar(int n) {
    if (!giro_listo) return;
    float suma = 0.0f;
    int ok = 0;
    for (int i = 0; i < n; i++) {
        int16_t z;
        if (giro_crudo(&z)) { suma += z; ok++; }
        sleep_us(1000);
    }
    if (ok > 0) bias = suma / ok;
}

void giro_ajustar_bias(void) {
    if (!giro_listo) return;
    int16_t z;
    // si lo estan moviendo no se toca el bias
    if (giro_crudo(&z) && fabsf((float)z - bias) < 30.0f)
        bias += 0.002f * ((float)z - bias);
}

float giro_bias_dps(void) { return bias * DPS_POR_CUENTA; }
