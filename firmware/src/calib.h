/**
 * calib.h — parâmetros de calibração da unidade (gravados na flash).
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float us_level;     // µs que deixa a concha nivelada com o cabo nivelado
    float deg_per_us;   // inclinação da concha por µs (o sinal é o sentido do servo)
    float us_min, us_max;
} servo_cal_t;

typedef struct {
    uint32_t    magic;
    uint32_t    version;
    float       gyro_bias[3];   // °/s, referencial do chip
    float       mount[3][3];    // v_cabo = mount · v_chip
    servo_cal_t roll, pitch;
    uint32_t    flags;          // CAL_* abaixo: o que já foi calibrado
    uint32_t    crc;
} calib_t;

#define CAL_GYRO    (1u << 0)
#define CAL_AXES    (1u << 1)
#define CAL_SERVOS  (1u << 2)
#define CAL_DIRFIX  (1u << 3)   // sentido dos servos já corrigido (inversão pedida em 30/11 aplicada uma vez)

void     calib_defaults(calib_t *c);
bool     calib_load_flash(calib_t *c);         // false = flash vazia/corrompida (fica o padrão)
bool     calib_save_flash(const calib_t *c);   // usa flash_safe_execute (seguro com FreeRTOS SMP)
void     calib_print_header(const calib_t *c); // imprime um calib.h equivalente

/* cópia global protegida; quem usa guarda a geração e recarrega quando mudar */
void     calib_get(calib_t *out);
void     calib_set(const calib_t *in);
uint32_t calib_generation(void);
void     calib_global_init(void);
bool     calib_take_pending_save(void);  // true uma vez se a carga alterou a calibração e ela deve ser regravada
