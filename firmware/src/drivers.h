/**
 * drivers.h — MPU6050, servos (PWM 50 Hz) e OLED SSD1306 128x32.
 * MPU no MPU_I2C (só o tIMU usa); OLED no OLED_I2C (só o tDisplay usa, com i2cMutex).
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

/* ---------- MPU6050 ---------- */
bool    mpu_init(uint8_t *whoami);                              // ±4 g, ±500 °/s, filtro ~94 Hz, 200 Hz
bool    mpu_read(float acc_g[3], float gyro_dps[3], float *temp_c);   // leitura em rajada (14 bytes)

/* ---------- Servos ---------- */
void    servo_init(void);                       // 1 tick = 1 µs, período 20 ms; começa SEM pulso
void    servo_write(uint16_t us_roll, uint16_t us_pitch);
void    servo_enable(bool on);                  // off = sem pulso (servo solto)

/* ---------- OLED ---------- */
bool    oled_init(void);
void    oled_clear(void);
void    oled_text(int col, int row, const char *s); // col 0..20 (6 px), row 0..3 (8 px)
bool    oled_flush_page(int page);              // envia 1 das 4 páginas (128 bytes)
void    oled_bar(int row, float pct, float mark1, float mark2);   // barra 0–100 % com marcas nos limiares
