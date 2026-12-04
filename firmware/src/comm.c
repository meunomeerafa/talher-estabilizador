/**
 * comm.c — tComm (núcleo 1, prioridade 2): terminal USB com comandos, telemetria e calibração guiada.
 * Única tarefa que usa printf (as outras só publicam estado).
 */
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/watchdog.h"
#include "FreeRTOS.h"
#include "task.h"
#include "app_config.h"
#include "shared.h"
#include "calib.h"
#include "attitude.h"
#include "tasks.h"
#include "autocal.h"
#include "ai.h"

#define DT_IMU (IMU_PERIOD_MS * 1e-3f)
#ifndef FW_VERSION
#define FW_VERSION "dev"
#endif

static bool s_stream;
/* gravação de dados de treino da IA: imprime "AI,<classe>,f0..f5" a cada inferência até s_rec_fim */
static int        s_rec_cls = -1;
static TickType_t s_rec_fim;
static uint32_t   s_rec_seq;
static int        s_rec_n;

/* ---------------------------------------------------------------- entrada */
static int getc_nb(void) {
    int c = getchar_timeout_us(0);
    return c == PICO_ERROR_TIMEOUT ? -1 : c;
}

/* Lê uma linha (bloqueia esta tarefa, não as outras). Retorna false se estourar o tempo ou receber 'q'. */
static bool read_line(char *buf, int max, uint32_t timeout_ms) {
    int n = 0;
    TickType_t t0 = xTaskGetTickCount();
    for (;;) {
        int c = getc_nb();
        if (c < 0) {
            if (timeout_ms && xTaskGetTickCount() - t0 > pdMS_TO_TICKS(timeout_ms)) return false;
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        if (c == '\r' || c == '\n') {
            if (n == 0 && c == '\n') continue;
            buf[n] = 0;
            printf("\n");
            return !(n == 1 && (buf[0] == 'q' || buf[0] == 'Q'));
        }
        if ((c == 8 || c == 127) && n > 0) { n--; printf("\b \b"); continue; }
        if (n < max - 1 && isprint(c)) { buf[n++] = (char)c; putchar(c); }
    }
}

static bool wait_enter(void) {
    char b[8];
    printf("   [Enter para continuar, q + Enter para cancelar] ");
    return read_line(b, sizeof b, 300000);
}

static bool read_float(const char *prompt, float *out) {
    char b[24];
    for (;;) {
        printf("%s", prompt);
        if (!read_line(b, sizeof b, 300000)) return false;
        for (char *p = b; *p; p++) if (*p == ',') *p = '.';
        char *end;
        float v = strtof(b, &end);
        if (end != b) { *out = v; return true; }
        printf("   Não entendi. Digite só o número (ex.: -12.5) ou q para cancelar.\n");
    }
}

static void send_cmd(cmd_type_t t, int32_t a, int32_t b) {
    cmd_t c = {t, a, b};
    xQueueSend(qCmd, &c, pdMS_TO_TICKS(50));
}

/* ---------------------------------------------------------------- calibração */
static bool accum(uint32_t ms, imu_accum_t *a) {
    imu_accum_start();
    vTaskDelay(pdMS_TO_TICKS(ms));
    imu_accum_stop(a);
    if (a->n < ms / IMU_PERIOD_MS / 2) { printf("   Poucas amostras do IMU (%lu). O MPU6050 está respondendo? (status)\n", (unsigned long)a->n); return false; }
    return true;
}

static void cal_giro(void) {
    printf("\n== Calibração do giroscópio ==\nDeixe a colher PARADA (em qualquer posição). Os servos ficam soltos\n"
           "durante a medida (a vibração deles atrapalha). Medindo por 3 s...\n");
    send_cmd(CMD_RELAX, 1, 0);
    vTaskDelay(pdMS_TO_TICKS(500));             // espera a vibração morrer
    imu_accum_t a;
    bool ok_acc = accum(3000, &a);
    send_cmd(CMD_RELAX, 0, 0);
    if (!ok_acc) return;
    float m[3], sd[3];
    for (int i = 0; i < 3; i++) {
        m[i] = a.g[i] / a.n;
        float var = a.g2[i] / a.n - m[i] * m[i];
        sd[i] = sqrtf(var > 0 ? var : 0);
    }
    if (sd[0] > 2.0f || sd[1] > 2.0f || sd[2] > 2.0f) {
        printf("   A colher se mexeu (desvio %.2f %.2f %.2f °/s). Apoie numa mesa e repita.\n", sd[0], sd[1], sd[2]);
        return;
    }
    calib_t c; calib_get(&c);
    memcpy(c.gyro_bias, m, sizeof m);
    c.flags |= CAL_GYRO;
    calib_set(&c);
    printf("   Bias: X %+.3f  Y %+.3f  Z %+.3f °/s  (ruído %.3f °/s). OK — use 'salvar' para gravar.\n", m[0], m[1], m[2], (sd[0] + sd[1] + sd[2]) / 3);
}

static void v_norm3(float v[3]) { float l = sqrtf(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]); if (l > 1e-9f) { v[0] /= l; v[1] /= l; v[2] /= l; } }

static const char *axis_name(const float v[3]) {
    static char s[16];
    int k = 0;
    for (int i = 1; i < 3; i++) if (fabsf(v[i]) > fabsf(v[k])) k = i;
    snprintf(s, sizeof s, "%c%c do chip (%.0f%%)", v[k] >= 0 ? '+' : '-', "XYZ"[k], fabsf(v[k]) * 100);
    return s;
}

static void cal_eixos(void) {
    calib_t c; calib_get(&c);
    printf("\n== Calibração dos eixos do IMU (montagem do MPU6050 no cabo) ==\n");
    if (!(c.flags & CAL_GYRO)) printf("   Dica: rode 'cal giro' antes (o bias entra nesta conta).\n");
    printf("1) Apoie o cabo NIVELADO numa mesa, com a colher para cima.\n");
    if (!wait_enter()) return;
    imu_accum_t a;
    if (!accum(2000, &a)) return;
    float y[3] = {a.a[0] / a.n, a.a[1] / a.n, a.a[2] / a.n};
    float g = sqrtf(y[0]*y[0] + y[1]*y[1] + y[2]*y[2]);
    if (fabsf(g - 1.0f) > 0.20f) { printf("   |a| = %.3f g (esperado ~1). Sensor mexendo ou com problema; repita.\n", g); return; }
    if (fabsf(g - 1.0f) > 0.05f)
        printf("   Aviso: |a| = %.3f g — o acelerômetro tem offset/escala de %.0f%% (comum no MPU6050). Seguindo:\n"
               "   o firmware usa só a direção da gravidade.\n", g, fabsf(g - 1.0f) * 100.0f);
    v_norm3(y);
    printf("   'Para cima' do cabo = %s\n", axis_name(y));

    printf("2) Agora incline a PONTA da colher para CIMA uns 30–45° (como quem levanta a colher\n"
           "   em direção à boca) em ~2 s e segure parado. Comece logo depois do Enter.\n");
    if (!wait_enter()) return;
    if (!accum(4000, &a)) return;
    float phi[3];
    for (int i = 0; i < 3; i++) phi[i] = (a.g[i] - a.n * c.gyro_bias[i]) * DT_IMU;   // graus
    float ang = sqrtf(phi[0]*phi[0] + phi[1]*phi[1] + phi[2]*phi[2]);
    if (ang < 15.0f) { printf("   Girou só %.0f°. Repita inclinando mais.\n", ang); return; }
    float z[3] = {phi[0], phi[1], phi[2]};
    v_norm3(z);
    float d = z[0]*y[0] + z[1]*y[1] + z[2]*y[2];
    if (fabsf(d) > 0.35f) { printf("   O giro não foi em torno do eixo lateral (|cos| = %.2f). Repita só levantando a ponta.\n", fabsf(d)); return; }
    for (int i = 0; i < 3; i++) z[i] -= d * y[i];
    v_norm3(z);
    float x[3] = {y[1]*z[2] - y[2]*z[1], y[2]*z[0] - y[0]*z[2], y[0]*z[1] - y[1]*z[0]};   // x = y × z
    printf("   Girou %.0f°. Lateral do cabo = %s;  ponta do cabo = %s\n", ang, axis_name(z), axis_name(x));
    for (int i = 0; i < 3; i++) { c.mount[0][i] = x[i]; c.mount[1][i] = y[i]; c.mount[2][i] = z[i]; }
    c.flags |= CAL_AXES;
    calib_set(&c);
    printf("   OK — montagem atualizada (veja 'dump'). Use 'salvar' para gravar.\n");
}

/* Calibra um servo: sentido + ganho (2 medidas) e zero (iterativo). Retorna false se cancelado. */
static bool cal_um_servo(calib_t *c, bool is_pitch) {
    servo_cal_t *s = is_pitch ? &c->pitch : &c->roll;
    const char *nome = is_pitch ? "PITCH (GP17)" : "ROLL (GP16)";
    printf("\n-- Servo %s --\n", nome);
    if (is_pitch) printf("   Meça a inclinação da COLHER para frente/trás: POSITIVO = ponta da colher para CIMA.\n");
    else          printf("   Meça a inclinação LATERAL da colher: POSITIVO = tomba para a DIREITA\n"
                         "   (olhando do cabo para a ponta).\n");
    printf("   Este passo move o servo no GP%d. Confira se é o servo do %s.\n", is_pitch ? PIN_SERVO_PITCH : PIN_SERVO_ROLL, is_pitch ? "pitch" : "roll");
    float us0 = s->us_level, a1, a2;
    #define MOVE(us) do { if (is_pitch) send_cmd(CMD_MANUAL, (int32_t)lroundf(c->roll.us_level), (int32_t)lroundf(us)); \
                          else          send_cmd(CMD_MANUAL, (int32_t)lroundf(us), (int32_t)lroundf(c->pitch.us_level)); \
                          vTaskDelay(pdMS_TO_TICKS(800)); } while (0)

    MOVE(us0 - 200);
    if (!read_float("   Servo em -200 µs. Ângulo medido (°): ", &a1)) return false;
    MOVE(us0 + 200);
    if (!read_float("   Servo em +200 µs. Ângulo medido (°): ", &a2)) return false;
    float k = (a2 - a1) / 400.0f;
    if (fabsf(a2 - a1) < 5.0f || fabsf(k) > 0.25f) {
        printf("   Variação de %.1f° em 400 µs não parece certa (esperado ~36°). Confira a medida e repita.\n", a2 - a1);
        if (fabsf(a2 - a1) < 5.0f)
            printf("   Se o OUTRO servo se mexeu, os pinos estão trocados: inverta PIN_SERVO_ROLL e PIN_SERVO_PITCH\n"
                   "   em app_config.h (hoje roll = GP%d, pitch = GP%d).\n", PIN_SERVO_ROLL, PIN_SERVO_PITCH);
        return false;
    }
    printf("   Sentido %s, %.2f µs/° (MG90S típico: ~11).\n", k > 0 ? "+" : "−", 1.0f / fabsf(k));

    float us = us0;
    for (int it = 0; it < 5; it++) {
        if (us < US_ABS_MIN + 50) us = US_ABS_MIN + 50;
        if (us > US_ABS_MAX - 50) us = US_ABS_MAX - 50;
        MOVE(us);
        float a;
        char pr[64];
        snprintf(pr, sizeof pr, "   Em %.0f µs. Ângulo medido (°): ", us);
        if (!read_float(pr, &a)) return false;
        if (fabsf(a) < 0.4f) break;
        us -= a / k;
    }
    s->us_level = us;
    s->deg_per_us = k;
    float span = Q_MAX_DEG / fabsf(k);
    s->us_min = fmaxf(US_ABS_MIN + 50, us - span);
    s->us_max = fminf(US_ABS_MAX - 50, us + span);
    printf("   Nível = %.0f µs; limites %.0f–%.0f µs (±%.0f°).\n", s->us_level, s->us_min, s->us_max, Q_MAX_DEG);
    #undef MOVE
    return true;
}

static void cal_servos(void) {
    printf("\n== Calibração dos servos ==\n"
           "Você precisa de um inclinômetro: o app de nível/inclinômetro do celular serve.\n"
           "Apoie o CABO nivelado na mesa e o celular (ou o inclinômetro) sobre a COLHER.\n"
           "A compensação fica desligada durante o processo. Em qualquer pergunta: q + Enter cancela.\n"
           "ATENÇÃO: mecanismo livre e longe do rosto.\n");
    if (!wait_enter()) return;
    calib_t c; calib_get(&c);
    bool ok = cal_um_servo(&c, true) && cal_um_servo(&c, false);
    send_cmd(CMD_MANUAL_OFF, 0, 0);
    if (!ok) { printf("   Cancelado. Nada foi alterado.\n"); return; }
    c.flags |= CAL_SERVOS | CAL_DIRFIX;
    calib_set(&c);
    printf("   Servos calibrados. Teste com 'comp on' e use 'salvar' para gravar.\n");
}

/* ---------------------------------------------------------------- comandos */
static void print_help(void) {
    printf("\nComandos:\n"
           "  status              estado geral (IMU, servos, bateria, falhas, calibração)\n"
           "  diag                diagnóstico elétrico do I2C (fios, SDA/SCL trocados, procura os módulos)\n"
           "  recalibrar          calibração automática (talher na posição inicial; siga o OLED)\n"
           "  inverter roll|pitch o servo compensa ao contrário? inverte o sentido (salva)\n"
           "  ajuste roll|pitch N move a posição inicial N µs (±300; ~11 µs = 1°) para nivelar a colher (salva)\n"
           "  stream on|off       telemetria CSV a 50 Hz (t_ms,cabo_p,cabo_r,q_p,q_r,us_r,us_p,fsr_pct,fsr_nivel)\n"
           "  comp on|off         liga/desliga a compensação\n"
           "  pred on|off         predição (avanço de fase de %d ms)\n"
           "  servo roll|pitch N  modo manual: põe o servo em N µs (sai com 'manual off')\n"
           "  manual off          volta ao modo automático\n"
           "  cal giro            bias do giroscópio (3 s parado)\n"
           "  cal eixos           montagem do MPU6050 (mesa + levantar a ponta)\n"
           "  cal servos          sentido, ganho e zero de cada servo (com inclinômetro)\n"
           "  salvar | carregar | padrao | dump\n"
           "  retomar             sai do modo seguro (depois de resolver a causa)\n"
           "  reiniciar\n"
           "  ai                  IA: classe atual (repouso/voluntario/tremor), frequência e características\n"
           "  ai auto on|off      predição automática quando a IA detecta tremor (padrão: on)\n"
           "  ai gravar C S       grava S segundos de dados da classe C (repouso|voluntario|tremor) p/ treinar\n", (int)(PRED_LEAD_S * 1000));
}

static void print_status(void) {
    calib_t c; calib_get(&c);
    attitude_t at; sensors_t se;
    bool has_at = xQueuePeek(qAttitude, &at, 0) == pdTRUE;
    bool has_se = xQueuePeek(qSensors, &se, 0) == pdTRUE;
    EventBits_t ev = xEventGroupGetBits(evFaults);
    printf("\n%s\n", g_boot_log);
    printf("IMU: %s (WHO_AM_I 0x%02X%s, %lu kHz)   OLED: %s (%lu kHz)\n", g_imu_ok ? "ok" : "SEM RESPOSTA", g_imu_whoami,
           g_imu_whoami == 0x68 ? "" : " — clone/outro chip", (unsigned long)g_i2c_khz, g_oled_ok ? "ok" : "não encontrado", (unsigned long)g_oled_khz);
    if (has_at) printf("Cabo: pitch %+6.1f°  roll %+6.1f°\n", at.pitch_deg, at.roll_deg);
    printf("Controle: %s%s%s%s | q pitch %+5.1f° roll %+5.1f° | µs roll %u pitch %u | PWM %s\n",
           g_ctrl.safe ? "MODO SEGURO " : "", g_ctrl.manual ? "MANUAL " : "",
           g_ctrl.comp_on ? "comp ON" : "comp OFF", g_ctrl.pred_on ? " +pred" : "",
           g_ctrl.q_pitch, g_ctrl.q_roll, g_ctrl.us_roll, g_ctrl.us_pitch, g_ctrl.pwm_on ? "on" : "off");
    printf("IA: %s", ai_class_name(g_ai_class));
    if (g_ai_class == AI_TREMOR) printf(" %.1f Hz", (double)g_ai_freq);
    printf("   auto-predição %s\n", g_ai_auto ? "ON" : "OFF");
    if (has_se) {
        printf("Força (FSR): %.0f %% — %s   VSYS %.2f V", se.fsr_pct, se.fsr_level == 2 ? "ALTA" : se.fsr_level == 1 ? "MÉDIA" : "BAIXA", se.vsys);
        if (se.bat_present)  printf("   Bateria %.2f V", se.vbat);
        if (se.temp_present) printf("   Temp %.1f °C", se.temp_c);
        printf("\n");
    }
    printf("Falhas: %s%s%s%s%s\n", ev & EV_IMU_FAULT ? "IMU " : "", ev & EV_BAT_CRIT ? "BAT_CRITICA " : "",
           ev & EV_BAT_LOW ? "BAT_BAIXA " : "", ev & EV_OVERTEMP ? "TEMP_ALTA " : "",
           (ev & (EV_IMU_FAULT | EV_BAT_CRIT | EV_BAT_LOW | EV_OVERTEMP)) ? "" : "nenhuma");
    printf("Calibração: giro %s | eixos %s | servos %s%s\n", (c.flags & CAL_GYRO) ? "ok" : "FALTA",
           (c.flags & CAL_AXES) ? "ok" : "FALTA", (c.flags & CAL_SERVOS) ? "ok" : "FALTA",
           (c.flags & (CAL_GYRO | CAL_AXES | CAL_SERVOS)) == (CAL_GYRO | CAL_AXES | CAL_SERVOS) ? "" : "  → rode os 'cal' antes de usar");
    printf("Memória livre: %u bytes\n", (unsigned)xPortGetFreeHeapSize());
}

static void handle_line(char *line) {
    char *a = strtok(line, " \t"), *b = strtok(NULL, " \t"), *cc = strtok(NULL, " \t");
    if (!a) return;
    for (char *p = a; *p; p++) *p = (char)tolower((unsigned char)*p);
    bool on = b && (!strcmp(b, "on") || !strcmp(b, "1") || !strcmp(b, "liga"));

    if (!strcmp(a, "ajuda") || !strcmp(a, "help") || !strcmp(a, "?")) print_help();
    else if (!strcmp(a, "status")) print_status();
    else if (!strcmp(a, "diag"))   { s_stream = false; diag_run(); }
    else if (!strcmp(a, "recalibrar")) { s_stream = false; printf("Coloque o talher na POSIÇÃO INICIAL e siga o OLED.\n"); autocal_run(); }
    else if (!strcmp(a, "inverter") && b && (!strcmp(b, "roll") || !strcmp(b, "pitch"))) {
        calib_t c; calib_get(&c);
        servo_cal_t *s = !strcmp(b, "roll") ? &c.roll : &c.pitch;
        s->deg_per_us = -s->deg_per_us;
        calib_set(&c);
        printf("Sentido do %s invertido (%s). %s\n", b, s->deg_per_us > 0 ? "+" : "−", calib_save_flash(&c) ? "Salvo." : "ERRO ao salvar.");
    }
    else if (!strcmp(a, "ajuste") && b && cc && (!strcmp(b, "roll") || !strcmp(b, "pitch"))) {
        int d = atoi(cc);
        if (d < -300 || d > 300) { printf("Ajuste entre -300 e +300 µs.\n"); return; }
        calib_t c; calib_get(&c);
        servo_cal_t *s = !strcmp(b, "roll") ? &c.roll : &c.pitch;
        s->us_level += d; s->us_min += d; s->us_max += d;
        if (s->us_min < US_ABS_MIN + 50) s->us_min = US_ABS_MIN + 50;
        if (s->us_max > US_ABS_MAX - 50) s->us_max = US_ABS_MAX - 50;
        calib_set(&c);
        printf("Posição inicial do %s agora em %.0f µs (%+d). %s\n", b, s->us_level, d, calib_save_flash(&c) ? "Salvo." : "ERRO ao salvar.");
    }
    else if (!strcmp(a, "stream")) { s_stream = on; if (on) printf("t_ms,cabo_p,cabo_r,q_p,q_r,us_r,us_p,fsr_pct,fsr_nivel\n"); }
    else if (!strcmp(a, "comp"))   { send_cmd(CMD_COMP, on, 0); printf("Compensação %s.\n", on ? "ligada" : "desligada"); }
    else if (!strcmp(a, "pred"))   { send_cmd(CMD_PRED, on, 0); printf("Predição %s.\n", on ? "ligada" : "desligada"); }
    else if (!strcmp(a, "manual") && b && !strcmp(b, "off")) { send_cmd(CMD_MANUAL_OFF, 0, 0); printf("Modo automático.\n"); }
    else if (!strcmp(a, "servo") && b && cc) {
        int us = atoi(cc);
        if (us < US_ABS_MIN || us > US_ABS_MAX) { printf("Faixa: %d–%d µs.\n", US_ABS_MIN, US_ABS_MAX); return; }
        int r = g_ctrl.us_roll, p = g_ctrl.us_pitch;
        if (!strcmp(b, "roll")) r = us; else if (!strcmp(b, "pitch")) p = us; else { printf("Use roll ou pitch.\n"); return; }
        send_cmd(CMD_MANUAL, r, p);
        printf("Manual: roll %d µs, pitch %d µs.\n", r, p);
    }
    else if (!strcmp(a, "cal") && b) {
        s_stream = false;
        if (!strcmp(b, "giro")) cal_giro();
        else if (!strcmp(b, "eixos")) cal_eixos();
        else if (!strcmp(b, "servos")) cal_servos();
        else printf("Use: cal giro | cal eixos | cal servos\n");
    }
    else if (!strcmp(a, "salvar"))   { calib_t c; calib_get(&c); printf(calib_save_flash(&c) ? "Gravado na flash.\n" : "ERRO ao gravar na flash.\n"); }
    else if (!strcmp(a, "carregar")) { calib_t c; if (calib_load_flash(&c)) { calib_set(&c); printf("Carregado da flash.\n"); } else printf("Flash sem calibração válida.\n"); }
    else if (!strcmp(a, "padrao"))   { calib_t c; calib_defaults(&c); calib_set(&c); printf("Valores padrão (não calibrado). 'salvar' para gravar.\n"); }
    else if (!strcmp(a, "dump"))     { calib_t c; calib_get(&c); calib_print_header(&c); }
    else if (!strcmp(a, "retomar"))  {
        sensors_t se;
        if (xQueuePeek(qSensors, &se, 0) == pdTRUE && (!se.bat_present || se.vbat > BAT_CRIT_V + 0.1f))
            xEventGroupClearBits(evFaults, EV_BAT_CRIT);
        send_cmd(CMD_SAFE_CLEAR, 0, 0);
        printf("Pedido enviado. Se a causa persistir, o modo seguro continua (veja 'status').\n");
    }
    else if (!strcmp(a, "ai")) {
        if (b && !strcmp(b, "auto") && cc) { g_ai_auto = !strcmp(cc, "on"); printf("Auto-predição pela IA %s.\n", g_ai_auto ? "ligada" : "desligada"); }
        else if (b && !strcmp(b, "gravar") && cc) {
            char *sg = strtok(NULL, " \t");
            int cls = !strcmp(cc, "repouso") ? AI_REPOUSO : !strcmp(cc, "voluntario") ? AI_VOLUNTARIO : !strcmp(cc, "tremor") ? AI_TREMOR : -1;
            int seg = sg ? atoi(sg) : 30;
            if (cls < 0 || seg < 1 || seg > 600) printf("Uso: ai gravar repouso|voluntario|tremor <segundos 1-600>\n");
            else {
                s_stream = false; s_rec_cls = cls; s_rec_n = 0; s_rec_seq = g_ai_seq;
                s_rec_fim = xTaskGetTickCount() + pdMS_TO_TICKS(seg * 1000);
                printf("Gravando '%s' por %d s (4 linhas/s). Salve tudo do terminal num .txt e rode tools/ia/treinar.py.\n"
                       "# AI,classe,log_P_lenta,log_P_tremor,log_P_alta,f_tremor_Hz,razao_tremor,forca_fsr\n", ai_class_label(cls), seg);
            }
        } else {
            const float *f = g_ai_feat;
            printf("IA: %s (última janela: %s)  tremor %.1f Hz  auto-predição %s\n"
                   "  P_lenta %.2f  P_tremor %.2f  P_alta %.2f  f %.2f Hz  razão %.3f  FSR %.0f%%  (%lu inferências)\n",
                   ai_class_name(g_ai_class), ai_class_name(g_ai_raw), (double)g_ai_freq, g_ai_auto ? "ON" : "OFF",
                   f[0], f[1], f[2], f[3], f[4], f[5], (unsigned long)g_ai_seq);
        }
    }
    else if (!strcmp(a, "reiniciar")) { printf("Reiniciando...\n"); vTaskDelay(pdMS_TO_TICKS(100)); watchdog_reboot(0, 0, 0); }
    else printf("Comando desconhecido: '%s'. Digite ajuda.\n", a);
}

/* ---------------------------------------------------------------- tarefa */
void task_comm(void *arg) {
    (void)arg;
    char line[64];
    int n = 0;
    bool greeted = false;
    EventBits_t last_ev = 0;
    TickType_t last_stream = 0;

    vTaskDelay(pdMS_TO_TICKS(1500));            // IMU e sensores começam a publicar
    /* calibração antiga com o sentido dos servos corrigido na carga: regrava uma vez */
    if (calib_take_pending_save()) {
        calib_t c; calib_get(&c);
        bool ok = calib_save_flash(&c);
        printf("[calibração] sentido dos dois servos invertido sobre a calibração gravada (%s)\n", ok ? "salvo" : "ERRO ao salvar");
    }
    /* calibração automática SÓ se a flash não tiver nenhuma calibração (1ª vez); depois, só com 'recalibrar' */
    if (autocal_needed()) autocal_run();

    for (;;) {
        if (!greeted && stdio_usb_connected()) {
            vTaskDelay(pdMS_TO_TICKS(300));
            calib_t c; calib_get(&c);
            printf("\n=== Colher estabilizadora — firmware FreeRTOS v%s ===\n%s\n", FW_VERSION, g_boot_log);
            if ((c.flags & (CAL_GYRO | CAL_AXES | CAL_SERVOS)) != (CAL_GYRO | CAL_AXES | CAL_SERVOS))
                printf("Unidade NÃO calibrada: ligue com o talher na POSIÇÃO INICIAL e siga o OLED,\n"
                       "ou digite 'recalibrar'.\n");
            print_help();
            printf("> ");
            greeted = true;
        }
        if (!stdio_usb_connected()) greeted = false;

        int c;
        static int prev;
        while ((c = getc_nb()) >= 0) {
            if (c == '\r' || c == '\n') {
                if (n == 0) { if (c == '\r' || prev != '\r') printf("\n%s\n> ", g_boot_log); prev = c; continue; }
                line[n] = 0;
                n = 0;
                printf("\n");
                handle_line(line);
                printf("> ");
            } else if ((c == 8 || c == 127) && n > 0) { n--; printf("\b \b"); }
            else if (n < (int)sizeof(line) - 1 && isprint(c)) { line[n++] = (char)c; putchar(c); }
            prev = c;
        }

        EventBits_t ev = xEventGroupGetBits(evFaults);
        EventBits_t novo = ev & ~last_ev;
        if (greeted && novo & (EV_SAFE_MODE | EV_IMU_FAULT | EV_BAT_CRIT | EV_BAT_LOW | EV_OVERTEMP)) {
            printf("\n[aviso] %s%s%s%s%s\n> ", novo & EV_SAFE_MODE ? "MODO SEGURO " : "", novo & EV_IMU_FAULT ? "falha no IMU " : "",
                   novo & EV_BAT_CRIT ? "bateria crítica " : "", novo & EV_BAT_LOW ? "bateria baixa " : "",
                   novo & EV_OVERTEMP ? "temperatura alta" : "");
        }
        if (greeted && (last_ev & EV_SAFE_MODE) && !(ev & EV_SAFE_MODE)) printf("\n[aviso] saiu do modo seguro\n> ");
        last_ev = ev;

        if (s_rec_cls >= 0) {
            if (g_ai_seq != s_rec_seq) {
                s_rec_seq = g_ai_seq;
                const float *f = g_ai_feat;
                printf("AI,%s,%.4f,%.4f,%.4f,%.3f,%.4f,%.1f\n", ai_class_label((uint8_t)s_rec_cls), f[0], f[1], f[2], f[3], f[4], f[5]);
                s_rec_n++;
            }
            if ((int32_t)(xTaskGetTickCount() - s_rec_fim) >= 0) { printf("# fim: %d janelas de '%s'\n> ", s_rec_n, ai_class_label((uint8_t)s_rec_cls)); s_rec_cls = -1; }
        }
        if (s_stream && xTaskGetTickCount() - last_stream >= pdMS_TO_TICKS(CTRL_PERIOD_MS)) {
            last_stream = xTaskGetTickCount();
            attitude_t at;
            sensors_t sx = {0};
            xQueuePeek(qSensors, &sx, 0);
            if (xQueuePeek(qAttitude, &at, 0) == pdTRUE)
                printf("%lu,%.2f,%.2f,%.2f,%.2f,%u,%u,%.1f,%u\n", (unsigned long)(time_us_32() / 1000), at.pitch_deg, at.roll_deg,
                       g_ctrl.q_pitch, g_ctrl.q_roll, g_ctrl.us_roll, g_ctrl.us_pitch, sx.fsr_pct, sx.fsr_level);
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}
