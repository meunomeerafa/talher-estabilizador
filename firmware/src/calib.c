#include "calib.h"
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/flash.h"
#include "hardware/flash.h"
#include "FreeRTOS.h"
#include "task.h"

#define CALIB_MAGIC    0x43414C31u   // "CAL1"
#define CALIB_VERSION  1u   // mantém a calibração já gravada (não força recalibrar)
#define CALIB_OFFSET   (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)   // último setor da flash

static calib_t s_cal;
static volatile uint32_t s_gen;

static uint32_t crc32(const uint8_t *p, size_t n) {
    uint32_t c = 0xFFFFFFFFu;
    while (n--) {
        c ^= *p++;
        for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (uint32_t)-(int32_t)(c & 1));
    }
    return ~c;
}

void calib_defaults(calib_t *c) {
    memset(c, 0, sizeof(*c));
    c->magic = CALIB_MAGIC;
    c->version = CALIB_VERSION;
    /* montagem nominal: eixos do chip = eixos do cabo (X para a ponta, Y para cima) */
    c->mount[0][0] = c->mount[1][1] = c->mount[2][2] = 1.0f;
    /* servos nominais: 1500 µs = nível, 11,1 µs/° (MG90S), sentido + (provavelmente errado até calibrar!) */
    servo_cal_t s = { .us_level = 1500, .deg_per_us = 1.0f / 11.11f, .us_min = 700, .us_max = 2300 };
    c->roll = s;
    c->pitch = s;
    c->flags = 0;
}

bool calib_load_flash(calib_t *c) {
    const calib_t *f = (const calib_t *)(XIP_BASE + CALIB_OFFSET);
    if (f->magic != CALIB_MAGIC || f->version != CALIB_VERSION) return false;
    if (crc32((const uint8_t *)f, offsetof(calib_t, crc)) != f->crc) return false;
    *c = *f;
    return true;
}

static void do_flash_write(void *param) {
    const uint8_t *page = (const uint8_t *)param;
    flash_range_erase(CALIB_OFFSET, FLASH_SECTOR_SIZE);
    flash_range_program(CALIB_OFFSET, page, FLASH_PAGE_SIZE);
}

bool calib_save_flash(const calib_t *c) {
    static uint8_t page[FLASH_PAGE_SIZE];
    _Static_assert(sizeof(calib_t) <= FLASH_PAGE_SIZE, "calib_t não cabe em uma página");
    calib_t tmp = *c;
    tmp.magic = CALIB_MAGIC;
    tmp.version = CALIB_VERSION;
    tmp.crc = crc32((const uint8_t *)&tmp, offsetof(calib_t, crc));
    memset(page, 0xFF, sizeof(page));
    memcpy(page, &tmp, sizeof(tmp));
    /* pausa o outro núcleo e as interrupções enquanto a flash está ocupada (seguro com FreeRTOS SMP) */
    int r = flash_safe_execute(do_flash_write, page, 1000);
    if (r != PICO_OK) return false;
    calib_t chk;
    return calib_load_flash(&chk) && memcmp(&chk, &tmp, sizeof(tmp)) == 0;
}

void calib_print_header(const calib_t *c) {
    printf("// calib.h — gerado pelo firmware (comando 'dump')\n");
    printf("#define GYRO_BIAS_X_DPS   %.4ff\n#define GYRO_BIAS_Y_DPS   %.4ff\n#define GYRO_BIAS_Z_DPS   %.4ff\n",
           c->gyro_bias[0], c->gyro_bias[1], c->gyro_bias[2]);
    printf("static const float IMU_MOUNT[3][3] = {   // v_cabo = IMU_MOUNT · v_chip\n");
    for (int i = 0; i < 3; i++)
        printf("  { %+.5ff, %+.5ff, %+.5ff },\n", c->mount[i][0], c->mount[i][1], c->mount[i][2]);
    printf("};\n");
    printf("#define ROLL_US_LEVEL     %.1ff\n#define ROLL_DEG_PER_US   %.6ff\n#define ROLL_US_MIN       %.0f\n#define ROLL_US_MAX       %.0f\n",
           c->roll.us_level, c->roll.deg_per_us, c->roll.us_min, c->roll.us_max);
    printf("#define PITCH_US_LEVEL    %.1ff\n#define PITCH_DEG_PER_US  %.6ff\n#define PITCH_US_MIN      %.0f\n#define PITCH_US_MAX      %.0f\n",
           c->pitch.us_level, c->pitch.deg_per_us, c->pitch.us_min, c->pitch.us_max);
    printf("// calibrado: giro=%s eixos=%s servos=%s\n",
           (c->flags & CAL_GYRO) ? "sim" : "nao", (c->flags & CAL_AXES) ? "sim" : "nao", (c->flags & CAL_SERVOS) ? "sim" : "nao");
}

static bool s_pending_save;

void calib_global_init(void) {
    if (!calib_load_flash(&s_cal)) calib_defaults(&s_cal);
    /* calibração antiga (sem CAL_DIRFIX): os dois servos compensavam ao contrário → inverte uma única vez,
     * mantendo todo o resto (bias, montagem, posição inicial). Regravada pelo tComm depois que o RTOS sobe. */
    if ((s_cal.flags & CAL_SERVOS) && !(s_cal.flags & CAL_DIRFIX)) {
        s_cal.roll.deg_per_us  = -s_cal.roll.deg_per_us;
        s_cal.pitch.deg_per_us = -s_cal.pitch.deg_per_us;
        s_cal.flags |= CAL_DIRFIX;
        s_pending_save = true;
    }
    s_gen = 1;
}

bool calib_take_pending_save(void) {
    bool r = s_pending_save;
    s_pending_save = false;
    return r;
}

void calib_get(calib_t *out) {
    taskENTER_CRITICAL();
    *out = s_cal;
    taskEXIT_CRITICAL();
}

void calib_set(const calib_t *in) {
    taskENTER_CRITICAL();
    s_cal = *in;
    s_gen++;
    taskEXIT_CRITICAL();
}

uint32_t calib_generation(void) { return s_gen; }
