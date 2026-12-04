/**
 * tasks.c — tIMU, tControl, tSupervisor, tSensors, tDisplay (tComm fica em comm.c).
 * Arquitetura: CLAUDE.md §4. Núcleo 0 = malha de controle; núcleo 1 = supervisão e interface.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "hardware/watchdog.h"
#include "hardware/i2c.h"
#include "FreeRTOS.h"
#include "task.h"
#include "app_config.h"
#include "ai.h"
#include "shared.h"
#include "calib.h"
#include "drivers.h"
#include "attitude.h"
#include "tasks.h"
#include "ai.h"

#define D2R 0.017453293f

/* ======================================================================
 * tIMU — núcleo 0, prioridade 5, 200 Hz
 * Lê o MPU6050, aplica bias e montagem, roda o filtro anti-vibração e publica qAttitude.
 * ====================================================================== */
static TaskHandle_t s_imu_task;

#if PIN_MPU_INT >= 0
static void mpu_int_isr(uint gpio, uint32_t events) {
    (void)gpio; (void)events;
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(s_imu_task, &woken);
    portYIELD_FROM_ISR(woken);
}
#endif

void task_imu(void *arg) {
    (void)arg;
    s_imu_task = xTaskGetCurrentTaskHandle();
    calib_t c;
    calib_get(&c);
    uint32_t gen = calib_generation();
    att_filter_t f = {0};
    bool mpu_ready = false;
    uint32_t fails = 0, prev_us = time_us_32();

#if PIN_MPU_INT >= 0
    gpio_init(PIN_MPU_INT);
    gpio_set_dir(PIN_MPU_INT, GPIO_IN);
    gpio_set_irq_enabled_with_callback(PIN_MPU_INT, GPIO_IRQ_EDGE_RISE, true, mpu_int_isr);
#endif
    TickType_t last = xTaskGetTickCount();

    for (;;) {
#if PIN_MPU_INT >= 0
        if (mpu_ready) ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(3 * IMU_PERIOD_MS));
        else vTaskDelay(pdMS_TO_TICKS(IMU_PERIOD_MS));
#else
        xTaskDelayUntil(&last, pdMS_TO_TICKS(IMU_PERIOD_MS));
#endif
        hb_imu_us = time_us_32();
        if (gen != calib_generation()) {          // calibração nova: recarrega e reinicia o filtro
            calib_get(&c);
            gen = calib_generation();
            f.init = false;
        }

        float acc[3], gyr[3];
        bool ok = false;
        /* o MPU tem barramento próprio (I2C1): só esta tarefa usa, sem mutex */
        if (g_diag_busy) { mpu_ready = false; continue; }
        if (!mpu_ready) {
            uint8_t id = 0;
            mpu_ready = mpu_init(&id);
            g_imu_whoami = id;
        }
        if (mpu_ready) ok = mpu_read(acc, gyr, NULL);
        if (!ok) {
            if (++fails >= IMU_FAIL_LIMIT) {
                g_imu_ok = false; mpu_ready = false; fails = 0;
                if (g_i2c_khz != I2C_BAUD_SLOW_HZ / 1000) {
                    i2c_set_baudrate(MPU_I2C, I2C_BAUD_SLOW_HZ);       // fios longos: tenta 100 kHz
                    g_i2c_khz = I2C_BAUD_SLOW_HZ / 1000;
                }
            }
            continue;
        }
        fails = 0;
        g_imu_ok = true;
        imu_accum_add(gyr, acc);                  // só acumula durante a calibração

        uint32_t now = time_us_32();
        float dt = (now - prev_us) * 1e-6f;
        prev_us = now;
        if (dt < 0.001f || dt > 0.05f) dt = IMU_PERIOD_MS * 1e-3f;

        float wc[3] = {(gyr[0] - c.gyro_bias[0]) * D2R, (gyr[1] - c.gyro_bias[1]) * D2R, (gyr[2] - c.gyro_bias[2]) * D2R};
        float w_h[3], a_h[3];
        mat_mul_vec(c.mount, wc, w_h);
        mat_mul_vec(c.mount, acc, a_h);

        if (!f.init) att_init(&f, a_h);
        else att_update(&f, w_h, a_h, dt, FILTER_TAU_S, FILTER_KP);

        attitude_t at;
        att_up(&f, at.u);
        memcpy(at.w, w_h, sizeof(at.w));
        static uint8_t ai_div;
        if (++ai_div >= 2) {                      // IA: giro do cabo em °/s a 100 Hz
            ai_div = 0;
            float w_dps[3] = {w_h[0] / D2R, w_h[1] / D2R, w_h[2] / D2R};
            ai_push(w_dps);
        }
        att_handle_tilt(at.u, &at.pitch_deg, &at.roll_deg);
        at.t_us = now;
        xQueueOverwrite(qAttitude, &at);
    }
}

/* ======================================================================
 * tControl — núcleo 0, prioridade 4, 50 Hz
 * IK de forma fechada → µs de cada servo. Modos: compensação, manual (calibração), seguro.
 * ====================================================================== */
static uint16_t us_from(const servo_cal_t *s, float q_deg) {
    float k = s->deg_per_us;
    if (fabsf(k) < 1e-4f) k = 1.0f / 11.11f;
    float us = s->us_level + q_deg / k;
    if (us < s->us_min) us = s->us_min;
    if (us > s->us_max) us = s->us_max;
    return (uint16_t)lroundf(us);
}

void task_control(void *arg) {
    (void)arg;
    calib_t c;
    calib_get(&c);
    uint32_t gen = calib_generation();
    /* sem calibração completa a IK compensa na direção errada e pode jogar um servo contra o batente
     * (servo travado puxa ~1 A → a fonte cai → o Pico reinicia em ciclo). Então só liga sozinho se calibrado. */
    bool comp_on = (c.flags & (CAL_GYRO | CAL_AXES | CAL_SERVOS)) == (CAL_GYRO | CAL_AXES | CAL_SERVOS);
    bool pred_on = false, manual = false, safe = false, latched = false, relax = false;
    uint16_t man_r = 1500, man_p = 1500;
    uint32_t safe_t0 = 0;
    servo_enable(true);
    TickType_t last = xTaskGetTickCount();

    for (;;) {
        xTaskDelayUntil(&last, pdMS_TO_TICKS(CTRL_PERIOD_MS));
        uint32_t now = time_us_32();
        hb_ctrl_us = now;
        if (gen != calib_generation()) { calib_get(&c); gen = calib_generation(); }

        cmd_t cmd;
        bool clear_req = false;
        while (xQueueReceive(qCmd, &cmd, 0) == pdTRUE) {
            switch (cmd.type) {
                case CMD_COMP:       comp_on = cmd.a != 0; break;
                case CMD_PRED:       pred_on = cmd.a != 0; break;
                case CMD_MANUAL:     manual = true; man_r = (uint16_t)cmd.a; man_p = (uint16_t)cmd.b; break;
                case CMD_MANUAL_OFF: manual = false; break;
                case CMD_SAFE_CLEAR: clear_req = true; break;
                case CMD_RELAX:      relax = cmd.a != 0; servo_enable(!relax); break;
            }
        }

        /* IA: tremor detectado (janela recente) → predição ligada sozinha, além do 'pred on' manual */
        bool ai_trem = AI_AUTO_PRED && g_ai_auto && g_ai_class == AI_TREMOR && (now - g_ai_us) < 1000000u;
        bool pred_eff = pred_on || ai_trem;

        EventBits_t ev = xEventGroupGetBits(evFaults);
        if ((ev & EV_SAFE_REQ) && !safe) {
            safe = true;
            safe_t0 = now;
            xEventGroupSetBits(evFaults, EV_SAFE_MODE);
        }
        if (safe) {
            if (ev & (EV_BAT_CRIT | EV_OVERTEMP)) latched = true;
            bool can_leave = !(ev & EV_SAFE_REQ) && (!latched || clear_req);
            if (can_leave) {
                safe = latched = false;
                xEventGroupClearBits(evFaults, EV_SAFE_MODE);
                servo_enable(!relax);
            }
        }

        attitude_t at;
        bool fresh = xQueuePeek(qAttitude, &at, 0) == pdTRUE && (now - at.t_us) < IMU_STALE_MS * 1000u;
        float qp = 0, qr = 0;
        uint16_t ur, up;

        if (safe) {
            /* nível e, depois de SAFE_RELEASE_MS, sem pulso (servo solto: não força nada perto do rosto) */
            ur = (uint16_t)lroundf(c.roll.us_level);
            up = (uint16_t)lroundf(c.pitch.us_level);
            if (now - safe_t0 > SAFE_RELEASE_MS * 1000u) servo_enable(false);
        } else if (manual) {
            ur = man_r;
            up = man_p;
        } else {
            if (fresh && comp_on) {
                float u[3] = {at.u[0], at.u[1], at.u[2]};
                if (pred_eff) att_predict_up(at.u, at.w, PRED_LEAD_S, u);
                ik_level(u, &qp, &qr);
                if (qp >  Q_MAX_DEG) qp =  Q_MAX_DEG;
                if (qp < -Q_MAX_DEG) qp = -Q_MAX_DEG;
                if (qr >  Q_MAX_DEG) qr =  Q_MAX_DEG;
                if (qr < -Q_MAX_DEG) qr = -Q_MAX_DEG;
            }
            ur = us_from(&c.roll, qr);
            up = us_from(&c.pitch, qp);
        }
        servo_write(ur, up);

        g_ctrl.us_roll = ur;  g_ctrl.us_pitch = up;
        g_ctrl.q_roll = qr;   g_ctrl.q_pitch = qp;
        g_ctrl.comp_on = comp_on; g_ctrl.pred_on = pred_eff;
        g_ctrl.manual = manual;   g_ctrl.safe = safe;
        g_ctrl.pwm_on = !relax && !(safe && now - safe_t0 > SAFE_RELEASE_MS * 1000u);
    }
}

/* ======================================================================
 * tSupervisor — núcleo 1, prioridade 3, 10 Hz
 * Decide o modo seguro e alimenta o watchdog (se tIMU ou tControl travar, o Pico reinicia).
 * ====================================================================== */
void task_supervisor(void *arg) {
    (void)arg;
    gpio_put(PIN_LED, 0);                 // FreeRTOS rodando: LED passa a piscar
    vTaskDelay(pdMS_TO_TICKS(1000));      // deixa o IMU iniciar antes de cobrar
    watchdog_enable(WDT_TIMEOUT_MS, true);
    uint32_t tick = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(SUP_PERIOD_MS));
        /* LED: 1 Hz normal, 5 Hz em modo seguro */
        tick++;
        /* LED: 1 Hz normal, 2,5 Hz calibrando, 5 Hz em modo seguro */
        if ((xEventGroupGetBits(evFaults) & EV_SAFE_MODE) || (g_autocal && tick % 2 == 0) || tick % 5 == 0)
            gpio_xor_mask(1u << PIN_LED);
        uint32_t now = time_us_32();
        bool imu_alive  = (now - hb_imu_us)  < 200000u;
        bool ctrl_alive = (now - hb_ctrl_us) < 200000u;

        attitude_t at;
        bool fresh = xQueuePeek(qAttitude, &at, 0) == pdTRUE && (now - at.t_us) < 200000u;
        if (fresh) xEventGroupClearBits(evFaults, EV_IMU_FAULT);
        else       xEventGroupSetBits(evFaults, EV_IMU_FAULT);

        EventBits_t ev = xEventGroupGetBits(evFaults);
        if (ev & (EV_IMU_FAULT | EV_BAT_CRIT | EV_OVERTEMP)) xEventGroupSetBits(evFaults, EV_SAFE_REQ);
        else                                                 xEventGroupClearBits(evFaults, EV_SAFE_REQ);

        if (imu_alive && ctrl_alive) watchdog_update();
    }
}

/* ======================================================================
 * tSensors — núcleo 1, prioridade 2, 5 Hz
 * ====================================================================== */
static float adc_volts(uint ch, int n) {
    adc_select_input(ch);
    uint32_t s = 0;
    for (int i = 0; i < n; i++) s += adc_read();
    return (s / (float)n) * 3.3f / 4096.0f;
}

/* força em % pela condutância do FSR (divisor: FSR_VCC → FSR → ADC → FSR_R_PULLDOWN → GND) */
static float fsr_force_pct(float v) {
    const float vcc = FSR_VCC;
    const float vmax = fminf(vcc, 3.3f) - 0.05f;           // topo útil do ADC
    if (v < 0.005f) return 0.0f;
    if (v > vmax) v = vmax;
    float r = FSR_R_PULLDOWN * (vcc / v - 1.0f);           // resistência atual do FSR
    float r_full = FSR_R_PULLDOWN * (vcc / vmax - 1.0f);   // resistência no topo da faixa
    if (r_full < FSR_R_MIN) r_full = FSR_R_MIN;
    float pct = 100.0f * r_full / r;
    return pct > 100.0f ? 100.0f : pct;
}

void task_sensors(void *arg) {
    (void)arg;
    adc_init();
    adc_gpio_init(PIN_ADC_FSR);
#if TEMP_SENSOR
    adc_gpio_init(PIN_ADC_TEMP);
#endif
#if BAT_MONITOR
    adc_gpio_init(PIN_ADC_BAT);
    int crit_count = 0;
#endif
    adc_gpio_init(29);
    sensors_t s = {0};
    bool first = true;
    uint32_t n = 0;
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        /* FSR a 50 Hz com filtro leve (~30 ms): acompanha o aperto e a soltura quase na hora */
        xTaskDelayUntil(&last, pdMS_TO_TICKS(FSR_PERIOD_MS));
        float fsr = fsr_force_pct(adc_volts(ADC_CH_FSR, 8));
        if (first) s.fsr_pct = fsr;
        s.fsr_pct += FSR_SMOOTH * (fsr - s.fsr_pct);
        /* classificação com histerese de 3 pontos para não piscar na fronteira */
        if (s.fsr_level == 0 && s.fsr_pct >= FSR_MEDIA_PCT) s.fsr_level = 1;
        if (s.fsr_level == 1 && s.fsr_pct >= FSR_ALTA_PCT)  s.fsr_level = 2;
        if (s.fsr_level == 2 && s.fsr_pct <  FSR_ALTA_PCT - 3.0f)  s.fsr_level = 1;
        if (s.fsr_level == 1 && s.fsr_pct <  FSR_MEDIA_PCT - 3.0f) s.fsr_level = 0;

        /* o resto (VSYS, temperatura, bateria) continua a 5 Hz */
        if (n++ % (SENS_PERIOD_MS / FSR_PERIOD_MS) != 0 && !first) { xQueueOverwrite(qSensors, &s); continue; }
        float vs = adc_volts(ADC_CH_VSYS, 8) * 3.0f;
        if (first) s.vsys = vs;
        s.vsys += 0.3f * (vs - s.vsys);

#if TEMP_SENSOR
        float vt = adc_volts(ADC_CH_TEMP, 32);
        float t = (TEMP_SENSOR == 1) ? vt / 0.010f : (vt - 0.5f) / 0.010f;
        if (first) s.temp_c = t;
        s.temp_c += 0.3f * (t - s.temp_c);
        s.temp_present = s.temp_c > -20.0f && s.temp_c < 150.0f;
        if (s.temp_present && s.temp_c > TEMP_MAX_C)                     xEventGroupSetBits(evFaults, EV_OVERTEMP);
        else if (!s.temp_present || s.temp_c < TEMP_MAX_C - 5.0f)        xEventGroupClearBits(evFaults, EV_OVERTEMP);
#endif
#if BAT_MONITOR
        float vb = adc_volts(ADC_CH_BAT, 32) * (BAT_R_TOP + BAT_R_BOT) / BAT_R_BOT;
        if (first) s.vbat = vb;
        s.vbat += 0.3f * (vb - s.vbat);
        s.bat_present = s.vbat > BAT_PRESENT_MIN_V;
        if (s.bat_present && s.vbat < BAT_WARN_V)               xEventGroupSetBits(evFaults, EV_BAT_LOW);
        else if (!s.bat_present || s.vbat > BAT_WARN_V + 0.1f)  xEventGroupClearBits(evFaults, EV_BAT_LOW);
        crit_count = (s.bat_present && s.vbat < BAT_CRIT_V) ? crit_count + 1 : 0;
        if (crit_count >= 5) xEventGroupSetBits(evFaults, EV_BAT_CRIT);   // trava; só 'retomar' limpa
#endif
        first = false;
        xQueueOverwrite(qSensors, &s);
    }
}

/* ======================================================================
 * tDisplay — núcleo 1, prioridade 1, 5 Hz
 * Envia uma página (128 bytes ≈ 3 ms a 400 kHz) por vez, soltando o mutex entre páginas
 * para o tIMU nunca esperar mais que isso no barramento compartilhado.
 * ====================================================================== */
void task_display(void *arg) {
    (void)arg;
    TickType_t last_try = 0;
    char l[22];
    vTaskDelay(pdMS_TO_TICKS(2000));      // mantém a tela de início visível
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(DISP_PERIOD_MS));
        if (g_diag_busy) { g_oled_ok = false; last_try = 0; continue; }
        if (!g_oled_ok) {
            if (xTaskGetTickCount() - last_try < pdMS_TO_TICKS(2000)) continue;
            last_try = xTaskGetTickCount();
            if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                g_oled_ok = oled_init();
                xSemaphoreGive(i2cMutex);
            }
            if (!g_oled_ok) continue;
        }

        attitude_t at = {0};
        sensors_t se = {0};
        bool has_at = xQueuePeek(qAttitude, &at, 0) == pdTRUE;
        bool has_se = xQueuePeek(qSensors, &se, 0) == pdTRUE;
        EventBits_t ev = xEventGroupGetBits(evFaults);

        oled_clear();
        if (g_autocal) {
            char a0[22], a1[22];
            taskENTER_CRITICAL();
            memcpy(a0, (const char *)g_ui[0], sizeof a0); memcpy(a1, (const char *)g_ui[1], sizeof a1);
            taskEXIT_CRITICAL();
            a0[21] = a1[21] = 0;
            oled_text(0, 0, "CALIBRACAO");
            oled_text(0, 1, a0);
            oled_text(0, 2, a1);
            if (has_at) { snprintf(l, sizeof l, "P%+5.1f* R%+5.1f*", at.pitch_deg, at.roll_deg); oled_text(0, 3, l); }
            for (int p = 0; p < 4; p++) {
                if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(10)) != pdTRUE) continue;
                bool ok = oled_flush_page(p);
                xSemaphoreGive(i2cMutex);
                if (!ok) { g_oled_ok = false; break; }
            }
            continue;
        }
        if (g_ctrl.safe)         snprintf(l, sizeof l, "MODO SEGURO");
        else if (g_ctrl.manual)  snprintf(l, sizeof l, "MANUAL / CALIB");
        else                     snprintf(l, sizeof l, "ESTAB %s%s", g_ctrl.comp_on ? "ON" : "OFF", g_ctrl.pred_on && g_ctrl.comp_on ? " +PRED" : "");
        oled_text(0, 0, l);
        /* linha 2: classe da IA (e a frequência do tremor) */
        if (g_ai_seq == 0)                 snprintf(l, sizeof l, "IA: ANALISANDO...");
        else if (g_ai_class == AI_TREMOR)  snprintf(l, sizeof l, "IA: TREMOR %.1fHZ", (double)g_ai_freq);
        else                               snprintf(l, sizeof l, "IA: %s", ai_class_name(g_ai_class));
        oled_text(0, 1, l);
        /* linha 3: força no FSR + classificação; linha 4: barra (ou a falha, se houver) */
        float fsr = has_se ? se.fsr_pct : 0.0f;
        snprintf(l, sizeof l, "FORCA %3.0f%% %s", fsr, fsr_level_name(has_se ? se.fsr_level : 0));
        oled_text(0, 2, l);
        if (ev & EV_IMU_FAULT)       { oled_text(0, 3, "FALHA NO IMU"); }
        else if (ev & EV_BAT_CRIT)   { oled_text(0, 3, "BATERIA CRITICA"); }
        else if (ev & EV_OVERTEMP)   { oled_text(0, 3, "TEMPERATURA ALTA"); }
        else if (ev & EV_BAT_LOW)    { oled_text(0, 3, "BATERIA BAIXA"); }
        else                         { oled_bar(3, fsr, FSR_MEDIA_PCT, FSR_ALTA_PCT); }

        for (int p = 0; p < 4; p++) {
            if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(10)) != pdTRUE) continue;
            bool ok = oled_flush_page(p);
            xSemaphoreGive(i2cMutex);
            if (!ok) { g_oled_ok = false; break; }
        }
    }
}
