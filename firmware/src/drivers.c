#include "drivers.h"
#include <ctype.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"
#include "app_config.h"
#include "font5x7.h"

#define I2C_TO_US 3000

static bool wr_reg(uint8_t addr, uint8_t reg, uint8_t val) {
    uint8_t b[2] = {reg, val};
    return i2c_write_timeout_us(MPU_I2C, addr, b, 2, false, I2C_TO_US) == 2;
}

static bool rd_regs(uint8_t addr, uint8_t reg, uint8_t *dst, size_t n) {
    if (i2c_write_timeout_us(MPU_I2C, addr, &reg, 1, true, I2C_TO_US) != 1) return false;
    return i2c_read_timeout_us(MPU_I2C, addr, dst, n, false, I2C_TO_US * 2) == (int)n;
}

/* ======================= MPU6050 ======================= */
#define ACC_LSB_PER_G     8192.0f   // ±4 g
#define GYRO_LSB_PER_DPS  65.5f     // ±500 °/s (tremor + movimento rápido do punho cabem com folga)

bool mpu_init(uint8_t *whoami) {
    uint8_t id = 0;
    if (!rd_regs(MPU_ADDR, 0x75, &id, 1)) return false;
    if (whoami) *whoami = id;
    bool ok = wr_reg(MPU_ADDR, 0x6B, 0x80);          // reset
    sleep_ms(100);
    ok &= wr_reg(MPU_ADDR, 0x6B, 0x01);              // acorda, clock = PLL do giro X
    sleep_ms(10);
    ok &= wr_reg(MPU_ADDR, 0x1A, 0x02);              // DLPF ~94 Hz (giro a 1 kHz)
    ok &= wr_reg(MPU_ADDR, 0x19, 4);                 // 1 kHz / (1+4) = 200 Hz
    ok &= wr_reg(MPU_ADDR, 0x1B, 0x08);              // giro ±500 °/s
    ok &= wr_reg(MPU_ADDR, 0x1C, 0x08);              // acel ±4 g
    ok &= wr_reg(MPU_ADDR, 0x37, 0x10);              // INT ativo alto, push-pull, limpa em qualquer leitura
    ok &= wr_reg(MPU_ADDR, 0x38, PIN_MPU_INT >= 0 ? 0x01 : 0x00);   // data ready
    return ok;
}

bool mpu_read(float acc_g[3], float gyro_dps[3], float *temp_c) {
    uint8_t b[14];
    if (!rd_regs(MPU_ADDR, 0x3B, b, 14)) return false;
    int16_t r[7];
    for (int i = 0; i < 7; i++) r[i] = (int16_t)((b[2*i] << 8) | b[2*i + 1]);
    for (int i = 0; i < 3; i++) {
        acc_g[i]    = r[i] / ACC_LSB_PER_G;
        gyro_dps[i] = r[4 + i] / GYRO_LSB_PER_DPS;
    }
    if (temp_c) *temp_c = r[3] / 340.0f + 36.53f;
    return true;
}

/* ======================= Servos ======================= */
void servo_init(void) {
    /* os dois servos podem estar em slices de PWM diferentes (GP19 = slice 1, GP20 = slice 2) */
    const uint pins[2] = {PIN_SERVO_ROLL, PIN_SERVO_PITCH};
    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_clkdiv(&cfg, (float)clock_get_hz(clk_sys) / 1000000.0f);   // 1 µs por tick
    pwm_config_set_wrap(&cfg, 20000 - 1);                                     // 20 ms
    for (int i = 0; i < 2; i++) {
        gpio_set_function(pins[i], GPIO_FUNC_PWM);
        uint sl = pwm_gpio_to_slice_num(pins[i]);
        pwm_init(sl, &cfg, false);
        pwm_set_gpio_level(pins[i], 0);
        pwm_set_enabled(sl, true);
    }
}

static bool s_pwm_on;
static uint16_t s_us_r = 1500, s_us_p = 1500;

void servo_write(uint16_t us_roll, uint16_t us_pitch) {
    if (us_roll < US_ABS_MIN) us_roll = US_ABS_MIN;
    if (us_roll > US_ABS_MAX) us_roll = US_ABS_MAX;
    if (us_pitch < US_ABS_MIN) us_pitch = US_ABS_MIN;
    if (us_pitch > US_ABS_MAX) us_pitch = US_ABS_MAX;
    s_us_r = us_roll; s_us_p = us_pitch;
    if (s_pwm_on) {
        pwm_set_gpio_level(PIN_SERVO_ROLL, us_roll);
        pwm_set_gpio_level(PIN_SERVO_PITCH, us_pitch);
    }
}

void servo_enable(bool on) {
    s_pwm_on = on;
    pwm_set_gpio_level(PIN_SERVO_ROLL, on ? s_us_r : 0);
    pwm_set_gpio_level(PIN_SERVO_PITCH, on ? s_us_p : 0);
}

/* ======================= OLED SSD1306 128x32 ======================= */
static uint8_t s_fb[4][128];

static bool oled_cmd(uint8_t c) {
    uint8_t b[2] = {0x00, c};
    return i2c_write_timeout_us(OLED_I2C, OLED_ADDR, b, 2, false, I2C_TO_US) == 2;
}

bool oled_init(void) {
    static const uint8_t seq[] = {
        0xAE, 0xD5, 0x80, 0xA8, 0x1F, 0xD3, 0x00, 0x40, 0x8D, 0x14, 0x20, 0x02,   // endereçamento por página
#if OLED_ROTATE_180
        0xA0, 0xC0,                                  // display montado girado 180°: espelha colunas e linhas
#else
        0xA1, 0xC8,
#endif
        0xDA, 0x02, 0x81, 0x8F, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0xAF
    };
    for (size_t i = 0; i < sizeof(seq); i++)
        if (!oled_cmd(seq[i])) return false;
    oled_clear();
    return true;
}

void oled_clear(void) { memset(s_fb, 0, sizeof(s_fb)); }

void oled_text(int col, int row, const char *s) {
    if (row < 0 || row > 3) return;
    for (int x = col * 6; *s && x + 5 <= 128; s++, x += 6) {
        int c = toupper((unsigned char)*s);
        if (c < 32 || c > 90) c = '?';
        for (int k = 0; k < 5; k++) s_fb[row][x + k] = FONT5X7[c - 32][k];
        if (x + 5 < 128) s_fb[row][x + 5] = 0;
    }
}

void oled_bar(int row, float pct, float mark1, float mark2) {
    if (row < 0 || row > 3) return;
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    int fill = (int)(pct * 1.27f + 0.5f);
    int m1 = (int)(mark1 * 1.27f), m2 = (int)(mark2 * 1.27f);
    for (int x = 0; x < 128; x++) {
        uint8_t col = 0x81;                          // contorno em cima e embaixo
        if (x == 0 || x == 127) col = 0xFF;          // laterais
        if (x <= fill) col |= 0x3C;                  // preenchimento (4 px no meio)
        if (x == m1 || x == m2) col |= 0x66;         // marcas dos limiares MÉDIA / ALTA
        s_fb[row][x] = col;
    }
}

bool oled_flush_page(int page) {
    if (!oled_cmd(0xB0 | (page & 3)) || !oled_cmd(0x00) || !oled_cmd(0x10)) return false;
    uint8_t buf[129];
    buf[0] = 0x40;
    memcpy(buf + 1, s_fb[page], 128);
    return i2c_write_timeout_us(OLED_I2C, OLED_ADDR, buf, sizeof(buf), false, I2C_TO_US * 3) == (int)sizeof(buf);
}
