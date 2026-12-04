#include "shared.h"
#include <string.h>
#include "task.h"

QueueHandle_t      qAttitude, qSensors, qCmd;
EventGroupHandle_t evFaults;
SemaphoreHandle_t  i2cMutex;

volatile uint32_t      hb_imu_us, hb_ctrl_us;
volatile ctrl_status_t g_ctrl;
volatile bool          g_imu_ok;
volatile uint8_t       g_imu_whoami;
volatile bool          g_oled_ok;
volatile uint32_t      g_i2c_khz = 400;
volatile uint32_t      g_oled_khz = 400;
volatile bool          g_diag_busy;
volatile bool          g_autocal;
volatile char          g_ui[2][22];
char                   g_boot_log[256];

static imu_accum_t s_acc;
static volatile bool s_acc_on;

void shared_init(void) {
    qAttitude = xQueueCreate(1, sizeof(attitude_t));
    qSensors  = xQueueCreate(1, sizeof(sensors_t));
    qCmd      = xQueueCreate(8, sizeof(cmd_t));
    evFaults  = xEventGroupCreate();
    i2cMutex  = xSemaphoreCreateMutex();      // mutex = herança de prioridade (tDisplay x tIMU)
    configASSERT(qAttitude && qSensors && qCmd && evFaults && i2cMutex);
}

void imu_accum_start(void) {
    taskENTER_CRITICAL();
    memset(&s_acc, 0, sizeof(s_acc));
    s_acc_on = true;
    taskEXIT_CRITICAL();
}

void imu_accum_stop(imu_accum_t *out) {
    taskENTER_CRITICAL();
    s_acc_on = false;
    *out = s_acc;
    taskEXIT_CRITICAL();
}

void imu_accum_add(const float gyro_dps[3], const float acc_g[3]) {
    if (!s_acc_on) return;
    taskENTER_CRITICAL();
    for (int i = 0; i < 3; i++) {
        s_acc.g[i]  += gyro_dps[i];
        s_acc.g2[i] += gyro_dps[i] * gyro_dps[i];
        s_acc.a[i]  += acc_g[i];
    }
    s_acc.n++;
    taskEXIT_CRITICAL();
}
