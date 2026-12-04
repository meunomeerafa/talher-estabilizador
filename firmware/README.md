# Firmware da colher estabilizadora (FreeRTOS + pico-sdk)

Firmware para Raspberry Pi Pico (RP2040) com FreeRTOS SMP nos dois núcleos. Implementa o mesmo laço do simulador:
IMU a 200 Hz com **filtro anti-vibração**, controle a 50 Hz com **IK de forma fechada**, calibração guiada pelo
terminal USB, gravação na flash, modo seguro e watchdog.

## Rodar sem compilar
1. Segure **BOOTSEL** e ligue o Pico no USB → aparece o drive `RPI-RP2`.
2. Arraste **`colher_rtos.uf2`** para o drive. O Pico reinicia sozinho.
3. Abra um terminal serial na porta do Pico (115200; ex.: PuTTY, `screen`, Serial Monitor do VS Code/Arduino)
   e **aperte Enter**: aparece o diagnóstico do boot. Digite `ajuda` para os comandos.

## Sinais de vida (sem terminal)
| O que você vê | Significado |
|---|---|
| LED do Pico **aceso fixo** | travou antes do FreeRTOS iniciar |
| LED **piscando devagar** (1 Hz) | FreeRTOS rodando, tudo ok |
| LED **piscando rápido** (5 Hz) | modo seguro: IMU sem resposta, bateria crítica ou temperatura alta (veja o OLED / `status`) |
| LED apagado | sem firmware rodando (regrave o .uf2) ou Pico sem energia |
| OLED "COLHER RTOS V1.1 / INICIANDO..." | tela desenhada **antes** do FreeRTOS: prova que o display e o I2C funcionam |

O boot testa o I2C a 400 kHz e, se o MPU6050 ou o OLED não responderem, cai para 100 kHz (fios longos).
O terminal funciona mesmo em monitores seriais que não ativam DTR.

## Montar o SDK e compilar
**Opção A — Windows/macOS/Linux, mais fácil:** instale a extensão **Raspberry Pi Pico** do VS Code. Ela instala o
pico-sdk, o compilador ARM, o CMake e o Ninja. Depois rode o `setup.ps1` (Windows) ou o `setup.sh` (Linux/macOS)
num terminal do VS Code, ou só abra a pasta e compile: o CMake baixa o FreeRTOS sozinho se não achar.

**Opção B — script:**
```bash
./setup.sh                                                 # Linux / macOS / WSL
powershell -ExecutionPolicy Bypass -File .\setup.ps1       # Windows
```
O script baixa **pico-sdk 2.1.1** e **FreeRTOS-Kernel V11.1.0** em `./lib` e gera `build/colher_rtos.uf2`.
Pré-requisitos: git, CMake ≥ 3.13, Ninja (ou make), `arm-none-eabi-gcc` e um compilador C do PC (o SDK compila o
picotool na primeira vez).

**Opção C — manual, se você já tem o SDK:**
```bash
export PICO_SDK_PATH=/caminho/pico-sdk
export FREERTOS_KERNEL_PATH=/caminho/FreeRTOS-Kernel   # opcional: sem ele o CMake baixa a V11.1.0
cmake -S . -B build -G Ninja && cmake --build build
```

## Pinagem (src/app_config.h) — esquema do usuário
| Sinal | Pino |
|---|---|
| OLED 0,91" (0x3C) — SDAD / SCLD | GP0 / GP1 (I2C0) |
| MPU6050 (0x68) — SDAMPU / SCLMPU | GP2 / GP3 (I2C1, barramento próprio) |
| SERVO1 = **pitch** / SERVO2 = **roll** | GP19 / GP20 (se estiverem trocados, inverta `PIN_SERVO_PITCH`/`PIN_SERVO_ROLL`) |
| FSR (sensor de força) | GP26 / ADC0 |
| 5 V → VSYS | pelo diodo D2 |
| Temperatura / bateria | não existem no esquema: `TEMP_SENSOR 0`, `BAT_MONITOR 0` |

> **Atenção às tensões:** os pinos do Pico aceitam no máximo 3,3 V. (1) O FSR está ligado ao **5 V** com 10 kΩ para
> o GND: apertado com força, o ADC passa de 3,3 V. Ligue o FSR no **3V3** (pino 36). (2) O OLED está no **5 V**:
> em muitos módulos os pull-ups do I2C vão para o VCC, e aí SDA/SCL ficam em 5 V. Meça SDA–GND com o Pico desligado
> do display; se der ~5 V, alimente o OLED pelo 3V3.

## Calibração automática (v2.0)
Não precisa de terminal. **Monte os horns com a colher nivelada quando os servos estão em 1500 µs** — essa é a
"posição inicial" (os servos vão para ela sozinhos ao receberem energia).

1. Ligue com o talher na **posição inicial**: cabo nivelado e apoiado, concha para cima.
2. O OLED mostra **"POSICAO INICIAL / NAO MEXA"** (LED piscando 2,5 Hz): não encoste por ~5 s.
   Mede o bias do giroscópio e o nível de referência do cabo.
3. O OLED mostra **"LEVANTE A PONTA"**: segurando pelo cabo, levante a ponta da colher 30–45° e segure
   parado ~1 s. Descobre a orientação do MPU6050 (funciona com o chip em qualquer posição).
4. **"CALIBRADO / SALVO NA FLASH"** → a estabilização liga sozinha (LED 1 Hz).

Nas próximas vezes o Pico carrega a calibração da flash e já começa estabilizando.
**Recalibrar:** digite `recalibrar` no terminal (a calibração automática só roda sozinha se a flash estiver vazia).

**Ajustes finos (terminal, ficam salvos):**
- Os dois servos já vêm com o sentido **invertido** (v2.1, conforme a montagem testada). Se algum eixo ainda compensar
  ao contrário → `inverter roll` ou `inverter pitch`.
- A colher não fica exatamente nivelada na posição inicial → `ajuste pitch 20` / `ajuste roll -10`
  (em µs; ~11 µs = 1°).

Os comandos antigos `cal giro`, `cal eixos` e `cal servos` (com inclinômetro) continuam disponíveis para uma
calibração mais precisa do sentido e do ganho de cada servo.

## FSR (sensor de força) no display
O OLED mostra **"FORCA 42% MEDIA"** e, na última linha, uma barra de 0–100 % com marcas nos limiares.
Lida 50×/s (responde em ~70 ms). A % é a **condutância** do FSR normalizada (proporcional à força, não satura cedo).
Classificação (histerese de 3 pontos): **BAIXA** < 8 % ≤ **MÉDIA** < 30 % ≤ **ALTA**. Se mudar a ligação, ajuste
`FSR_VCC` e `FSR_R_PULLDOWN` em app_config.h
(`FSR_MEDIA_PCT` / `FSR_ALTA_PCT` em app_config.h). Se houver falha, a última linha mostra a falha no lugar da barra.
O `status` e o `stream on` também mostram a força e o nível.

> O FSR deve ser alimentado pelo **3V3** (pino 36), não pelo 5 V: com 5 V e o resistor de 10 kΩ, um aperto firme
> passa de 3,3 V no GP26 (a leitura trava em 100 %) e pode danificar o Pico. Ao passar para o 3V3, troque o resistor
> de 10 kΩ por **47 kΩ**: fica seguro e ainda mais sensível ao toque leve.

## IA embarcada (v2.6)
Um classificador roda no próprio Pico e reconhece **REPOUSO / VOLUNTÁRIO / TREMOR** a partir do espectro do giroscópio
(FFT) e da força no FSR. O OLED mostra `IA: TREMOR 5.0HZ`, e com tremor a predição de fase liga sozinha (`+PRED`).
Vem com um modelo pré-treinado; para retreinar com dados reais (`ai gravar ...` + `tools/ia/treinar.py`) e para os
detalhes do método e dos resultados, veja **[tools/ia/README_IA.md](tools/ia/README_IA.md)**.

## Comandos
`status` · `recalibrar` · `inverter roll|pitch` · `ajuste roll|pitch <µs>` · `diag` · `stream on|off` · `comp on|off` · `pred on|off` · `servo roll|pitch <µs>` · `manual off` ·
`ai` · `ai auto on|off` · `ai gravar <classe> <s>` · `cal giro|eixos|servos` · `salvar` · `carregar` · `padrao` · `dump` (imprime um calib.h) · `retomar` · `reiniciar`

## Arquitetura
| Tarefa | Núcleo | Prioridade | Período | Função |
|---|---|---|---|---|
| tIMU | 0 | 5 | 200 Hz | MPU6050 → filtro anti-vibração → `qAttitude` |
| tControl | 0 | 4 | 50 Hz | IK + calibração → PWM; modos compensação / manual / seguro |
| tSupervisor | 1 | 3 | 10 Hz | falhas → modo seguro; watchdog (500 ms) |
| tComm | 1 | 2 | — | terminal USB, telemetria, calibração guiada |
| tSensors | 1 | 2 | 5 Hz | temperatura, bateria, VSYS → `qSensors` |
| tDisplay | 1 | 1 | 10 Hz | OLED, uma página por vez (solta o I2C entre páginas) |
| tAI | 1 | 1 | 4 Hz | IA: FFT + árvore de decisão → classe do movimento, auto-predição |

**Filtro anti-vibração (src/attitude.c):** o filtro complementar comum erra ~10° com tremor, porque o IMU fica a
~12 cm do punho e a aceleração do tremor (tangencial + centrípeta) se correlaciona com a inclinação. Aqui o giro é
integrado numa rotação completa e a inclinação é corrigida com a **média do acelerômetro no referencial do mundo**,
onde essa aceleração tem média zero. Teste no PC: `tools/test_attitude.c` (erro ≈ 0,24° RMS com tremor de 5 Hz).

**Segurança:** falha do IMU, bateria crítica (< 6,2 V) ou temperatura > 60 °C → modo seguro: servos no nível e,
após 3 s, sem pulso (soltos). Bateria/temperatura travam o modo seguro até `retomar`. Se tIMU ou tControl travarem,
o watchdog reinicia o Pico.

## Ajustes (src/app_config.h)
`Q_MAX_DEG` (curso), `PRED_LEAD_S` (predição), `FILTER_TAU_S` / `FILTER_KP` (filtro), limites de bateria e
temperatura, pinos. Fonte do OLED: `tools/gen_font.py` → `src/font5x7.h`.

## Teste em emulador
`cmake -DCOLHER_EMU_SINGLE_CORE=ON` gera uma variante de 1 núcleo que roda no emulador rp2040js (que não emula o
segundo núcleo). Serve só para testar boot, tarefas e terminal; na placa use sempre o build normal (2 núcleos).
