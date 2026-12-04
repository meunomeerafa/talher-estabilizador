/**
 * diag.c — comando 'diag': diagnóstico elétrico do I2C sem precisar de osciloscópio.
 *  1) nível de cada fio (pull-up externo? solto? preso em 0?)
 *  2) varredura completa nos pinos do esquema, nas duas orientações (SDA/SCL trocados)
 *  3) procura o MPU6050 (0x68/0x69) e o OLED (0x3C/0x3D) em QUALQUER par de pinos livres
 * Usa I2C por software (bit-bang, ~50 kHz, dreno aberto), então funciona com os pinos em qualquer ordem.
 */
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/gpio.h"
#include "FreeRTOS.h"
#include "task.h"
#include "app_config.h"
#include "shared.h"

#define HALF_US 10

static inline void rel(uint p) { gpio_set_dir(p, GPIO_IN); }            // solta: pull-up leva a 1
static inline void low(uint p) { gpio_put(p, 0); gpio_set_dir(p, GPIO_OUT); }

static void bb_setup(uint p) {
    gpio_init(p);
    gpio_set_dir(p, GPIO_IN);
    gpio_pull_up(p);            // pull-up interno fraco (~50 kΩ) ajuda se o módulo não tiver
}

/* 1 = ACK, 0 = NACK, -1 = barramento preso em 0 */
static int bb_probe(uint sda, uint scl, uint8_t addr) {
    rel(sda); rel(scl); busy_wait_us(HALF_US);
    if (!gpio_get(sda) || !gpio_get(scl)) return -1;
    low(sda); busy_wait_us(HALF_US); low(scl); busy_wait_us(HALF_US);          // START
    uint8_t b = (uint8_t)(addr << 1);                                          // escrita
    for (int i = 7; i >= 0; i--) {
        if (b & (1u << i)) rel(sda); else low(sda);
        busy_wait_us(HALF_US); rel(scl); busy_wait_us(HALF_US); low(scl);
    }
    rel(sda); busy_wait_us(HALF_US); rel(scl); busy_wait_us(HALF_US);
    int ack = !gpio_get(sda);
    low(scl); busy_wait_us(HALF_US);
    low(sda); busy_wait_us(HALF_US); rel(scl); busy_wait_us(HALF_US); rel(sda); busy_wait_us(HALF_US);   // STOP
    return ack;
}

static const char *line_state(uint p) {
    gpio_init(p);
    gpio_set_dir(p, GPIO_IN);
    gpio_pull_down(p);  busy_wait_us(200);
    bool with_pd = gpio_get(p);
    gpio_disable_pulls(p); busy_wait_us(200);
    bool floating = gpio_get(p);
    gpio_pull_up(p);    busy_wait_us(200);
    bool with_pu = gpio_get(p);
    if (with_pd)               return "pull-up externo OK (módulo ligado e alimentado)";
    if (!with_pu)              return "PRESO EM 0 V: curto com GND, ou módulo SEM energia segurando a linha";
    if (!floating)             return "SEM pull-up externo (fio solto, pino errado ou módulo sem energia)";
    return "sem pull-up externo (flutuando)";
}

static void scan_pair(uint sda, uint scl, const char *nome) {
    bb_setup(sda); bb_setup(scl);
    int found = 0, stuck = 0;
    printf("   %s SDA=GP%u SCL=GP%u:", nome, sda, scl);
    for (int a = 0x08; a < 0x78; a++) {
        int r = bb_probe(sda, scl, (uint8_t)a);
        if (r < 0) { stuck = 1; break; }
        if (r) { printf(" 0x%02X%s", a, a == 0x68 || a == 0x69 ? "(MPU)" : (a == 0x3C || a == 0x3D) ? "(OLED)" : ""); found++; }
    }
    if (stuck) printf(" barramento preso em 0\n");
    else if (!found) printf(" nada respondeu\n");
    else printf("\n");
}

static bool usable(uint p) {
    if (p > 22) return false;                                   // 23–25, 29: uso interno do Pico; 26–28: ADC
    if (p == PIN_SERVO_ROLL || p == PIN_SERVO_PITCH) return false;
    return true;
}

static void restore(void) {
    for (uint p = 0; p <= 22; p++) {
        if (!usable(p)) continue;
        gpio_disable_pulls(p);
        gpio_set_dir(p, GPIO_IN);
    }
    gpio_set_function(PIN_MPU_SDA, GPIO_FUNC_I2C);  gpio_set_function(PIN_MPU_SCL, GPIO_FUNC_I2C);
    gpio_set_function(PIN_OLED_SDA, GPIO_FUNC_I2C); gpio_set_function(PIN_OLED_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(PIN_MPU_SDA);  gpio_pull_up(PIN_MPU_SCL);
    gpio_pull_up(PIN_OLED_SDA); gpio_pull_up(PIN_OLED_SCL);
}

void diag_run(void) {
    g_diag_busy = true;
    vTaskDelay(pdMS_TO_TICKS(50));                  // tIMU e tDisplay param de usar o I2C
    printf("\n== Diagnóstico do I2C ==\n1) Nível de cada fio (sem nada transmitindo):\n");
    const struct { uint pin; const char *n; } L[] = {
        {PIN_MPU_SDA, "MPU  SDA"}, {PIN_MPU_SCL, "MPU  SCL"}, {PIN_OLED_SDA, "OLED SDA"}, {PIN_OLED_SCL, "OLED SCL"}};
    for (int i = 0; i < 4; i++) printf("   %s (GP%u): %s\n", L[i].n, L[i].pin, line_state(L[i].pin));

    printf("2) Varredura nos pinos do esquema (normal e com SDA/SCL trocados):\n");
    scan_pair(PIN_MPU_SDA, PIN_MPU_SCL, "MPU  normal ");
    scan_pair(PIN_MPU_SCL, PIN_MPU_SDA, "MPU  trocado");
    scan_pair(PIN_OLED_SDA, PIN_OLED_SCL, "OLED normal ");
    scan_pair(PIN_OLED_SCL, PIN_OLED_SDA, "OLED trocado");

    printf("3) Procurando MPU (0x68/0x69) e OLED (0x3C/0x3D) em todos os pares de GP0–GP22 (exceto servos)...\n");
    const uint8_t addrs[4] = {0x68, 0x69, 0x3C, 0x3D};
    int hits = 0;
    for (uint sda = 0; sda <= 22; sda++) {
        if (!usable(sda)) continue;
        for (uint scl = 0; scl <= 22; scl++) {
            if (scl == sda || !usable(scl)) continue;
            bb_setup(sda); bb_setup(scl);
            for (int k = 0; k < 4; k++) {
                if (bb_probe(sda, scl, addrs[k]) == 1) {
                    printf("   ENCONTRADO 0x%02X (%s) com SDA=GP%u e SCL=GP%u\n", addrs[k], k < 2 ? "MPU6050" : "OLED", sda, scl);
                    hits++;
                }
            }
            gpio_disable_pulls(sda); gpio_disable_pulls(scl);
        }
        if (sda % 4 == 3) vTaskDelay(1);            // deixa as outras tarefas respirarem
    }
    if (!hits) printf("   Nenhum módulo respondeu em nenhum par de pinos.\n");

    restore();
    g_diag_busy = false;
    printf("Como ler: 'pull-up OK' mas nada responde = SDA/SCL trocados ou módulo com defeito;\n"
           "'sem pull-up' = fio não chega naquele pino (ou módulo sem energia); 'preso em 0' = curto ou módulo sem VCC.\n"
           "Se algo foi ENCONTRADO em outros pinos, me diga quais e eu ajusto o app_config.h.\n");
}
