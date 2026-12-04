/**
 * shared.h — objetos do RTOS e tipos trocados entre as tarefas (CLAUDE.md §4.2).
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "event_groups.h"

/* qAttitude — mailbox (len 1, xQueueOverwrite) escrito pelo tIMU */
typedef struct {
    float    u[3];        // "para cima" do mundo no referencial do cabo
    float    w[3];        // giro no referencial do cabo (rad/s)
    float    pitch_deg;   // inclinação do cabo (ponta para cima > 0)
    float    roll_deg;    // inclinação do cabo (tomba p/ direita > 0)
    uint32_t t_us;        // carimbo de tempo (time_us_32)
} attitude_t;

/* qSensors — mailbox escrito pelo tSensors */
typedef struct {
    float temp_c;
    float vbat;
    float vsys;
    float fsr_pct;      // força no FSR, 0–100 % da faixa do ADC
    uint8_t fsr_level;  // 0 = BAIXA, 1 = MÉDIA, 2 = ALTA
    bool  bat_present;
    bool  temp_present;
} sensors_t;

/* qCmd — fila de comandos para o tControl */
typedef enum {
    CMD_COMP,          // a = 0/1
    CMD_PRED,          // a = 0/1
    CMD_MANUAL,        // a = µs roll, b = µs pitch (entra no modo manual)
    CMD_MANUAL_OFF,
    CMD_SAFE_CLEAR,    // tenta sair do modo seguro
    CMD_RELAX,         // a = 1: servos sem pulso (soltos); a = 0: volta ao normal
} cmd_type_t;

typedef struct { cmd_type_t type; int32_t a, b; } cmd_t;

/* evFaults — bits do event group */
#define EV_BAT_LOW      (1u << 0)
#define EV_BAT_CRIT     (1u << 1)
#define EV_OVERTEMP     (1u << 2)
#define EV_IMU_FAULT    (1u << 3)
#define EV_SAFE_MODE    (1u << 4)
#define EV_SAFE_REQ     (1u << 5)   // tSupervisor pede modo seguro; tControl executa

extern QueueHandle_t      qAttitude, qSensors, qCmd;
extern EventGroupHandle_t evFaults;
extern SemaphoreHandle_t  i2cMutex;

/* batimentos (time_us_32 da última volta de cada tarefa crítica) */
extern volatile uint32_t hb_imu_us, hb_ctrl_us;

/* status do controle, só leitura para tComm/tDisplay */
typedef struct {
    uint16_t us_roll, us_pitch;
    float    q_roll, q_pitch;
    bool     comp_on, pred_on, manual, safe, pwm_on;
} ctrl_status_t;
extern volatile ctrl_status_t g_ctrl;

/* status do IMU (para status/telemetria) */
extern volatile bool    g_imu_ok;
extern volatile uint8_t g_imu_whoami;
extern volatile bool    g_oled_ok;
extern volatile uint32_t g_i2c_khz;      // barramento do MPU
extern volatile uint32_t g_oled_khz;
extern volatile bool    g_diag_busy;    // 'diag' usando os pinos: tIMU/tDisplay não mexem no I2C
extern volatile bool    g_autocal;      // calibração automática em andamento (OLED mostra g_ui)
extern volatile char    g_ui[2][22];
extern char             g_boot_log[256];   // diagnóstico do boot, mostrado no terminal

/* Acumulador de amostras CRUAS do IMU (referencial do chip) para a calibração */
typedef struct {
    float    g[3];      // soma do giro (°/s)
    float    g2[3];     // soma dos quadrados do giro
    float    a[3];      // soma do acelerômetro (g)
    uint32_t n;
} imu_accum_t;
void imu_accum_start(void);
void imu_accum_stop(imu_accum_t *out);
void imu_accum_add(const float gyro_dps[3], const float acc_g[3]);   // chamado pelo tIMU

void shared_init(void);
static inline const char *fsr_level_name(uint8_t l) { return l == 2 ? "ALTA" : l == 1 ? "MEDIA" : "BAIXA"; }
