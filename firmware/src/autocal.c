/**
 * autocal.c — calibração automática na partida, guiada pelo OLED (sem terminal).
 *
 * Quando roda: 1ª vez (flash sem calibração), comando 'recalibrar', ou FSR apertado ao ligar.
 *  1) "POSICAO INICIAL / NAO MEXA": o talher na posição inicial, servos no pulso de referência (1500 µs).
 *     Mede o bias do giroscópio e a direção "para cima" do cabo (= nível de referência).
 *  2) "LEVANTE A PONTA": o usuário levanta a ponta 30–45°; o eixo desse giro é o eixo lateral do cabo.
 *     Com "para cima" + "lateral", sai a montagem completa do MPU6050 (qualquer orientação).
 *  3) Grava tudo na flash e liga a estabilização.
 * Servos: a posição inicial = US_INICIAL (o horn deve estar montado com a colher nivelada nesse pulso);
 * o sentido vem de SERVO_*_DIR (corrija com 'inverter roll|pitch' se compensar ao contrário).
 */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "FreeRTOS.h"
#include "task.h"
#include "app_config.h"
#include "shared.h"
#include "calib.h"
#include "autocal.h"

#define DT_IMU (IMU_PERIOD_MS * 1e-3f)

static void ui(const char *l1, const char *l2) {
    taskENTER_CRITICAL();
    snprintf((char *)g_ui[0], sizeof g_ui[0], "%s", l1);
    snprintf((char *)g_ui[1], sizeof g_ui[1], "%s", l2);
    taskEXIT_CRITICAL();
    printf("[calibração] %s — %s\n", l1, l2);
}

static void cmd(cmd_type_t t, int32_t a) {
    cmd_t c = {t, a, 0};
    xQueueSend(qCmd, &c, pdMS_TO_TICKS(50));
}

static void v_norm(float v[3]) { float l = sqrtf(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]); if (l > 1e-9f) { v[0] /= l; v[1] /= l; v[2] /= l; } }

bool autocal_needed(void) {
    calib_t c;
    calib_get(&c);
    return (c.flags & (CAL_GYRO | CAL_AXES | CAL_SERVOS)) != (CAL_GYRO | CAL_AXES | CAL_SERVOS);
}

/* espera o talher ficar parado por ms e devolve as médias; false se mexeu */
static bool still_window(uint32_t ms, float gmean[3], float amean[3], float *gsd_max) {
    imu_accum_start();
    vTaskDelay(pdMS_TO_TICKS(ms));
    imu_accum_t a;
    imu_accum_stop(&a);
    if (a.n < ms / IMU_PERIOD_MS / 2) return false;
    float sdm = 0;
    for (int i = 0; i < 3; i++) {
        gmean[i] = a.g[i] / a.n;
        amean[i] = a.a[i] / a.n;
        float var = a.g2[i] / a.n - gmean[i] * gmean[i];
        float sd = sqrtf(var > 0 ? var : 0);
        if (sd > sdm) sdm = sd;
    }
    *gsd_max = sdm;
    return sdm < AUTOCAL_STILL_DPS;
}

void autocal_run(void) {
    g_autocal = true;
    cmd(CMD_COMP, 0);                      // servos parados na posição inicial
    cmd(CMD_MANUAL_OFF, 0);
    calib_t c;
    calib_get(&c);

    /* 0) precisa do IMU (alimentado pela fonte) */
    int waited = 0;
    while (!g_imu_ok) {
        if (waited++ % 10 == 0) ui("SEM IMU", "LIGUE A FONTE");
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    /* 1) posição inicial, parado */
    float gm[3], am[3], sd = 0;
    ui("POSICAO INICIAL", "NAO MEXA");
    vTaskDelay(pdMS_TO_TICKS(1500));       // tempo de soltar a mão
    int tries = 0;
    while (!still_window(3000, gm, am, &sd)) {
        char l2[22];
        snprintf(l2, sizeof l2, "MEXEU %.1f - DE NOVO", sd);
        ui("POSICAO INICIAL", l2);
        if (++tries > 20) { ui("FALHOU", "REINICIE"); g_autocal = false; return; }
    }
    float up[3] = {am[0], am[1], am[2]};
    float gnorm = sqrtf(up[0]*up[0] + up[1]*up[1] + up[2]*up[2]);
    v_norm(up);
    printf("[calibração] bias %.2f %.2f %.2f °/s | |a| = %.3f g\n", gm[0], gm[1], gm[2], gnorm);

    /* 2) levantar a ponta: integra o giro até passar de 20° e parar */
    ui("LEVANTE A PONTA", "30-45 GRAUS E SEGURE");
    float phi[3] = {0, 0, 0};
    bool got = false;
    TickType_t t0 = xTaskGetTickCount();
    int still_chunks = 0;
    while (xTaskGetTickCount() - t0 < pdMS_TO_TICKS(AUTOCAL_AXIS_TIMEOUT_S * 1000)) {
        imu_accum_start();
        vTaskDelay(pdMS_TO_TICKS(200));
        imu_accum_t a;
        imu_accum_stop(&a);
        float wmax = 0;
        for (int i = 0; i < 3; i++) {
            phi[i] += (a.g[i] - a.n * gm[i]) * DT_IMU;          // graus
            float w = fabsf(a.g[i] / (a.n ? a.n : 1) - gm[i]);
            if (w > wmax) wmax = w;
        }
        float ang = sqrtf(phi[0]*phi[0] + phi[1]*phi[1] + phi[2]*phi[2]);
        still_chunks = (wmax < 3.0f) ? still_chunks + 1 : 0;
        if (ang > 20.0f && still_chunks >= 3) { got = true; break; }
    }

    float y[3] = {up[0], up[1], up[2]}, z[3], x[3];
    if (got) {
        float zz[3] = {phi[0], phi[1], phi[2]};
        v_norm(zz);
        float d = zz[0]*y[0] + zz[1]*y[1] + zz[2]*y[2];
        if (fabsf(d) > 0.5f) got = false;                      // girou de lado, não levantou a ponta
        else { for (int i = 0; i < 3; i++) z[i] = zz[i] - d * y[i]; v_norm(z); }
    }
    if (!got) {
        /* sem o 2º passo: chuta o eixo do chip mais perpendicular ao "para cima" como ponta (X) */
        ui("SEM EIXO LATERAL", "USANDO PADRAO");
        float best = 2; int k = 0;
        for (int i = 0; i < 3; i++) if (fabsf(y[i]) < best) { best = fabsf(y[i]); k = i; }
        float e[3] = {0, 0, 0}; e[k] = 1;
        float d = e[0]*y[0] + e[1]*y[1] + e[2]*y[2];
        for (int i = 0; i < 3; i++) x[i] = e[i] - d * y[i];
        v_norm(x);
        z[0] = x[1]*y[2] - x[2]*y[1]; z[1] = x[2]*y[0] - x[0]*y[2]; z[2] = x[0]*y[1] - x[1]*y[0];   // z = x × y
        vTaskDelay(pdMS_TO_TICKS(2000));
    } else {
        x[0] = y[1]*z[2] - y[2]*z[1]; x[1] = y[2]*z[0] - y[0]*z[2]; x[2] = y[0]*z[1] - y[1]*z[0];   // x = y × z
    }

    /* 3) monta e grava */
    memcpy(c.gyro_bias, gm, sizeof gm);
    for (int i = 0; i < 3; i++) { c.mount[0][i] = x[i]; c.mount[1][i] = y[i]; c.mount[2][i] = z[i]; }
    const float k = 1.0f / US_PER_DEG;
    c.roll.us_level  = US_INICIAL_ROLL;   c.roll.deg_per_us  = SERVO_ROLL_DIR  * k;
    c.pitch.us_level = US_INICIAL_PITCH;  c.pitch.deg_per_us = SERVO_PITCH_DIR * k;
    servo_cal_t *s[2] = {&c.roll, &c.pitch};
    for (int i = 0; i < 2; i++) {
        s[i]->us_min = fmaxf(US_ABS_MIN + 50, s[i]->us_level - Q_MAX_DEG * US_PER_DEG);
        s[i]->us_max = fminf(US_ABS_MAX - 50, s[i]->us_level + Q_MAX_DEG * US_PER_DEG);
    }
    c.flags = CAL_GYRO | CAL_AXES | CAL_SERVOS | CAL_DIRFIX;
    calib_set(&c);
    bool saved = calib_save_flash(&c);
    ui("CALIBRADO", saved ? "SALVO NA FLASH" : "ERRO AO SALVAR");
    vTaskDelay(pdMS_TO_TICKS(2500));
    cmd(CMD_COMP, 1);
    g_autocal = false;
}
