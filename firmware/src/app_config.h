/**
 * app_config.h — fonte única de pinos, períodos, prioridades e limites.
 * Mantenha em sincronia com o CLAUDE.md (§3.2 pinagem, §4 arquitetura).
 */
#pragma once

/* ======================= Pinagem — esquema do usuário (27/11/2026) ======================= */
#define OLED_I2C            i2c0     // display: SDAD / SCLD
#define PIN_OLED_SDA        0
#define PIN_OLED_SCL        1
#define MPU_I2C             i2c1     // MPU6050: SDAMPU / SCLMPU (barramento separado do display)
#define PIN_MPU_SDA         2
#define PIN_MPU_SCL         3
#define I2C_BAUD_HZ         400000
#define I2C_BAUD_SLOW_HZ    100000   // se um módulo não responder a 400 kHz (fios longos), cai para 100 kHz
#define PIN_LED             25       // LED do Pico: pisca 1 Hz = rodando; 5 Hz = modo seguro; aceso fixo = travou no boot

#define PIN_SERVO_PITCH     19       // SERVO1 (conector P1) — eixo 1 = pitch no diagrama de blocos
#define PIN_SERVO_ROLL      20       // SERVO2 (conector P2). Se estiverem trocados, inverta estes dois números.

#define PIN_MPU_INT         (-1)     // -1 = sem INT (tIMU roda por tempo, 5 ms)

#define PIN_ADC_FSR         26       // FSR (sensor de força) — ADC0
#define ADC_CH_FSR          0
#define ADC_CH_VSYS         3        // GP29 = VSYS/3 (Pico; não usar no Pico W)

/* Sensores opcionais que NÃO estão no esquema atual (deixe 0 enquanto não existirem:
 * pino de ADC solto lê valores aleatórios e dispararia falsos alarmes) */
#define TEMP_SENSOR         0        // 0 = sem sensor; 1 = LM35; 2 = TMP36 (no PIN_ADC_TEMP)
#define PIN_ADC_TEMP        27
#define ADC_CH_TEMP         1
#define BAT_MONITOR         0        // 1 = divisor da bateria no PIN_ADC_BAT
#define PIN_ADC_BAT         28
#define ADC_CH_BAT          2

#define MPU_ADDR            0x68
#define OLED_ADDR           0x3C
#define OLED_ROTATE_180     1        // 1 = imagem girada 180° (display montado de cabeça para baixo); 0 = normal

/* Divisor da bateria: Vbat -> R_TOP -> ADC1 -> R_BOT -> GND */
#define BAT_R_TOP           100000.0f
#define BAT_R_BOT           47000.0f

/* ======================= Tempo ======================= */
#define IMU_PERIOD_MS       5        // 200 Hz
#define CTRL_PERIOD_MS      20       // 50 Hz (o MG90S só aceita um pulso a cada 20 ms)
#define SUP_PERIOD_MS       100      // 10 Hz
#define SENS_PERIOD_MS      200      // 5 Hz (VSYS, temperatura, bateria)
#define FSR_PERIOD_MS       20       // 50 Hz: o FSR acompanha o aperto quase sem atraso
#define DISP_PERIOD_MS      100      // 10 Hz

/* ======================= Prioridades (maior = mais urgente) ======================= */
#define PRIO_IMU            5
#define PRIO_CONTROL        4
#define PRIO_SUPERVISOR     3
#define PRIO_COMM           2
#define PRIO_SENSORS        2
#define PRIO_DISPLAY        1
#define PRIO_AI             1

#define CORE0_MASK          (1u << 0)   // malha de controle isolada
#define CORE1_MASK          (1u << 1)   // supervisão e interface

/* ======================= Calibração automática na partida ======================= */
#define US_INICIAL_ROLL     1500.0f  // pulso da "posição inicial" (monte o horn com a colher nivelada neste pulso)
#define US_INICIAL_PITCH    1500.0f
#define US_PER_DEG          11.11f   // MG90S: ~1000 µs para 90°
#define SERVO_ROLL_DIR      (-1)     // invertido a pedido (27→30/11): 'inverter roll' no terminal troca de novo (fica salvo)
#define SERVO_PITCH_DIR     (-1)     // invertido a pedido; 'inverter pitch' troca de novo
#define AUTOCAL_STILL_DPS   2.0f     // "parado" = desvio do giro abaixo disso
#define AUTOCAL_AXIS_TIMEOUT_S 30    // tempo para levantar a ponta

/* ======================= FSR (sensor de força) ======================= */
/* % = tensão no ADC / 3,3 V. Com o FSR no 3V3 e 10 kΩ para o GND: sem toque ≈ 0 %, aperto forte → ~90 %. */
/* Escala de força (v2.5): % = condutância do FSR / condutância no topo da faixa do ADC.
 * A condutância de um FSR é ~proporcional à força, então a % cresce junto com o aperto (não satura cedo). */
#define FSR_VCC             5.0f     // tensão que alimenta o FSR (esquema atual: 5 V; recomendado: 3,3 V)
#define FSR_R_PULLDOWN      10000.0f // resistor do FSR para o GND (recomendado com 3V3: 47 kΩ)
#define FSR_R_MIN           1000.0f  // resistência considerada "100 %" quando o ADC não satura (FSR no 3V3)
#define FSR_MEDIA_PCT       8.0f     // abaixo: BAIXA  (meio-termo entre v2.1 e v2.4: FSR ≈ 85 kΩ)
#define FSR_ALTA_PCT        30.0f    // a partir daqui: ALTA (≈ 19 kΩ)
#define FSR_SMOOTH          0.3f     // filtro a 50 Hz: 0.6 = instantâneo (v2.4); 0.3 ≈ 70 ms

/* ======================= Filtro e controle ======================= */
#define FILTER_TAU_S        0.5f     // passa-baixa do acelerômetro no referencial do mundo
#define FILTER_KP           2.0f     // ganho da correção de inclinação (rad/s por rad)
#define Q_MAX_DEG           75.0f    // curso máximo das juntas em torno do nível
#define PRED_LEAD_S         0.025f   // avanço de fase da predição (≈ atraso total da malha)
#define US_ABS_MIN          500      // limites físicos do pulso
#define US_ABS_MAX          2500

/* ======================= Segurança ======================= */
#define IMU_STALE_MS        50       // atitude mais velha que isso = IMU parado
#define IMU_FAIL_LIMIT      10       // leituras I2C seguidas com erro = falha do IMU
#define BAT_PRESENT_MIN_V   3.0f     // abaixo disso: divisor/bateria não ligados (ignora)
#define BAT_WARN_V          6.6f     // 3,3 V/célula
#define BAT_CRIT_V          6.2f     // 3,1 V/célula -> modo seguro
#define TEMP_MAX_C          60.0f
#define WDT_TIMEOUT_MS      500
#define SAFE_RELEASE_MS     3000     // modo seguro: depois disso os servos ficam sem pulso (soltos)

/* ======================= Pilhas (palavras de 32 bits) ======================= */
#define STACK_IMU           1024
#define STACK_CONTROL       1024
#define STACK_SUPERVISOR    512
#define STACK_COMM          2048
#define STACK_SENSORS       512
#define STACK_DISPLAY       768
#define STACK_AI            768

/* ---- IA embarcada (classificador de movimento) ---- */
#define AI_PERIOD_MS        250     // uma inferência a cada 250 ms sobre a janela de 1,28 s
#define AI_AUTO_PRED        1       // liga a predição sozinha quando a IA detecta TREMOR
#define AI_TREM_MIN_LOGP    0.6f    // trava física: sem energia na faixa 3–12 Hz (log10(1+P) < 0,6 ≈ ±0,1° a 5 Hz)
                                    // não é tremor, mesmo que o espectro seja "plano" (ruído do sensor parado)
