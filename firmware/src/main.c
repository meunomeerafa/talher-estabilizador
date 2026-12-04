/**
 * Colher estabilizadora — firmware FreeRTOS (SMP, 2 núcleos) para Raspberry Pi Pico.
 * Visão geral: CLAUDE.md §4. Pinagem e parâmetros: app_config.h.
 *
 * Sinais de vida (sem precisar de terminal):
 *   LED do Pico aceso fixo  → travou antes do FreeRTOS iniciar
 *   LED piscando 1 Hz        → FreeRTOS rodando normalmente
 *   LED piscando 5 Hz        → modo seguro (veja o OLED ou 'status')
 *   OLED "COLHER RTOS"       → tela de início, desenhada ANTES do FreeRTOS (testa o display sozinho)
 */
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "FreeRTOS.h"
#include "task.h"
#include "app_config.h"
#include "shared.h"
#include "calib.h"
#include "drivers.h"
#include "tasks.h"
#include "ai.h"

#ifndef FW_VERSION
#define FW_VERSION "dev"
#endif

static void create(TaskFunction_t fn, const char *name, uint32_t stack, UBaseType_t prio, UBaseType_t core_mask) {
    TaskHandle_t h;
#if configNUMBER_OF_CORES > 1
    BaseType_t ok = xTaskCreateAffinitySet(fn, name, stack, NULL, prio, core_mask, &h);
#else
    (void)core_mask;
    BaseType_t ok = xTaskCreate(fn, name, stack, NULL, prio, &h);
#endif
    if (ok != pdPASS) panic("falha ao criar a tarefa %s", name);
}

static bool probe(i2c_inst_t *bus, uint8_t addr) {
    uint8_t d;
    return i2c_read_timeout_us(bus, addr, &d, 1, false, 3000) >= 0;
}

/* inicia um barramento e testa o módulo a 400 kHz; se não responder, tenta 100 kHz */
static bool bus_up(i2c_inst_t *bus, uint sda, uint scl, uint8_t addr, volatile uint32_t *khz) {
    i2c_init(bus, I2C_BAUD_HZ);
    gpio_set_function(sda, GPIO_FUNC_I2C);
    gpio_set_function(scl, GPIO_FUNC_I2C);
    gpio_pull_up(sda);                          // reforço; os módulos normalmente já têm pull-up
    gpio_pull_up(scl);
    sleep_ms(20);
    if (probe(bus, addr)) { *khz = I2C_BAUD_HZ / 1000; return true; }
    i2c_set_baudrate(bus, I2C_BAUD_SLOW_HZ);
    if (probe(bus, addr)) { *khz = I2C_BAUD_SLOW_HZ / 1000; return true; }
    i2c_set_baudrate(bus, I2C_BAUD_HZ);
    *khz = I2C_BAUD_HZ / 1000;
    return false;
}

int main(void) {
    stdio_init_all();
    gpio_init(PIN_LED);
    gpio_set_dir(PIN_LED, GPIO_OUT);
    gpio_put(PIN_LED, 1);                       // aceso fixo até o FreeRTOS assumir

    sleep_ms(50);                               // dá tempo dos módulos ligarem
    bool mpu  = bus_up(MPU_I2C,  PIN_MPU_SDA,  PIN_MPU_SCL,  MPU_ADDR,  &g_i2c_khz);
    bool oled = bus_up(OLED_I2C, PIN_OLED_SDA, PIN_OLED_SCL, OLED_ADDR, &g_oled_khz);

    calib_global_init();                        // lê a calibração da flash (ou usa o padrão)
    calib_t c;
    calib_get(&c);
    bool calibrado = (c.flags & (CAL_GYRO | CAL_AXES | CAL_SERVOS)) == (CAL_GYRO | CAL_AXES | CAL_SERVOS);

    /* tela de início — desenhada sem RTOS */
    if (oled && oled_init()) {
        char l[22];
        oled_text(0, 0, "COLHER RTOS V" FW_VERSION);
        oled_text(0, 1, "INICIANDO...");
        snprintf(l, sizeof l, "MPU %s %luK", mpu ? "OK" : "--", (unsigned long)g_i2c_khz);
        oled_text(0, 2, l);
        oled_text(0, 3, calibrado ? "CALIBRADO" : "SEM CALIBRACAO");
        for (int p = 0; p < 4; p++) oled_flush_page(p);
        g_oled_ok = true;
    }
    snprintf(g_boot_log, sizeof g_boot_log,
             "Boot: MPU6050 (0x%02X, GP%d/GP%d): %s %lu kHz | OLED (0x%02X, GP%d/GP%d): %s %lu kHz | calibração: %s",
             MPU_ADDR, PIN_MPU_SDA, PIN_MPU_SCL, mpu ? "respondeu" : "NÃO respondeu", (unsigned long)g_i2c_khz,
             OLED_ADDR, PIN_OLED_SDA, PIN_OLED_SCL, oled ? "respondeu" : "NÃO respondeu", (unsigned long)g_oled_khz,
             calibrado ? "ok" : "falta");

    servo_init();                               // começa sem pulso; o tControl liga já no nível
    shared_init();

    /* núcleo 0: malha de controle */
    create(task_imu,        "tIMU",        STACK_IMU,        PRIO_IMU,        CORE0_MASK);
    create(task_control,    "tControl",    STACK_CONTROL,    PRIO_CONTROL,    CORE0_MASK);
    /* núcleo 1: supervisão e interface */
    create(task_supervisor, "tSupervisor", STACK_SUPERVISOR, PRIO_SUPERVISOR, CORE1_MASK);
    create(task_comm,       "tComm",       STACK_COMM,       PRIO_COMM,       CORE1_MASK);
    create(task_sensors,    "tSensors",    STACK_SENSORS,    PRIO_SENSORS,    CORE1_MASK);
    create(task_display,    "tDisplay",    STACK_DISPLAY,    PRIO_DISPLAY,    CORE1_MASK);
    create(task_ai,         "tAI",         STACK_AI,         PRIO_AI,         CORE1_MASK);

    vTaskStartScheduler();
    for (;;) { }
}

/* ---------- ganchos de segurança do FreeRTOS ---------- */
void vApplicationStackOverflowHook(TaskHandle_t t, char *name) {
    (void)t;
    panic("estouro de pilha na tarefa %s", name);
}

void vApplicationMallocFailedHook(void) {
    panic("sem memória (heap do FreeRTOS)");
}
