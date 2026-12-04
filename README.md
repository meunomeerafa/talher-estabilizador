# Talher estabilizador

Talher de baixo custo que mantém a colher nivelada para pessoas com mobilidade reduzida no punho (por exemplo, depois
de um AVC, com artrite, paralisia cerebral ou lesão medular). Um IMU no cabo mede a inclinação e dois servos giram a
colher no sentido contrário, corrigindo as duas rotações que derrubam a comida: **roll** (pronação e supinação do
antebraço) e **pitch** (flexão e extensão do punho).

Projeto Integrado das disciplinas **Instrumentação e Microcontroladores** e **Sistemas Microcontrolados**,
Engenharia de Controle e Automação, Instituto Mauá de Tecnologia, 2º semestre de 2026.

**Equipe:** Gabriel Chicchi Grunspan, João Luiz du Plessis Lang, Luigi Pieroni da Silva e Rafael Guida.

![Protótipo montado](fotos/foto1.jpeg)

## O que tem no projeto

| Requisito | Como foi atendido |
|---|---|
| Dois sensores (analógico + digital) | FSR 7,5 mm (força da pegada, ADC0) e MPU6050 (acelerômetro e giroscópio, I2C) |
| Processamento local | Raspberry Pi Pico (RP2040): filtro de atitude, cinemática inversa, IA |
| RTOS | FreeRTOS SMP nos 2 núcleos, 7 tarefas |
| Comunicação | I2C0 (OLED), I2C1 (MPU6050), USB-CDC (terminal), PWM (servos) |
| Interface | OLED 0,91" 128x32: modo, classe da IA e força da pegada |
| Atuadores | 2 servos MG90S (pitch e roll) |
| PCB própria | esquema e layout em `hardware/` |
| Bônus de IA | árvore de decisão sobre a FFT do giroscópio (repouso, voluntário, tremor) |

## Estrutura do repositório

```
firmware/        código-fonte (C, pico-sdk 2.1.1, FreeRTOS-Kernel V11.1.0) e o binário colher_rtos.uf2
  src/           tarefas, filtro de atitude (attitude.c), IA (ai*.c), drivers, calibração
  tools/         testes no PC (test_attitude.c, test_ai.c) e treino da IA (tools/ia/treinar.py)
hardware/        esquema elétrico, layout da PCB e Gerbers para fabricação
cad/             modelo SolidWorks (Talher_Completo.SLDASM) e STL para impressão 3D
fotos/           protótipo montado
apresentacao/    slides da apresentação final
docs/            figuras de apoio e relatório técnico
LISTA_DE_MATERIAIS.md
```

## Ligações (pinagem final)

| Sinal | Pino do Pico |
|---|---|
| OLED SDA / SCL (I2C0, 0x3C) | GP0 / GP1 |
| MPU6050 SDA / SCL (I2C1, 0x68) | GP2 / GP3 |
| Servo 1 (conector P1) = pitch | GP19 (PWM 50 Hz) |
| Servo 2 (conector P2) = roll | GP20 (PWM 50 Hz) |
| FSR (divisor com R1 = 10 kΩ para o GND) | GP26 / ADC0 |
| 5 V da fonte (após a chave) | VSYS pelo diodo Schottky D2 |

![Esquema elétrico](hardware/esquema_eletrico.png)

## Como usar

### Gravar o firmware (sem compilar)
1. Segure o botão **BOOTSEL** do Pico e ligue o cabo USB no computador. Aparece o drive `RPI-RP2`.
2. Copie `firmware/colher_rtos.uf2` para esse drive. O Pico reinicia sozinho.

### Compilar
Veja `firmware/README.md`. Resumo: instale a extensão **Raspberry Pi Pico** do VS Code e rode `firmware/setup.ps1`
(Windows) ou `firmware/setup.sh` (Linux/macOS). O script baixa o pico-sdk e o FreeRTOS e gera `build/colher_rtos.uf2`.

### Primeira vez: calibração automática
1. Monte os horns dos servos com a colher nivelada quando os servos estão em 1500 µs (posição inicial).
2. Ligue o talher apoiado, com o cabo nivelado e a colher para cima. O OLED mostra **POSICAO INICIAL / NAO MEXA**:
   não encoste por cerca de 5 s.
3. O OLED mostra **LEVANTE A PONTA**: segurando pelo cabo, levante a ponta 30 a 45° e segure parado.
4. O OLED mostra **CALIBRADO / SALVO NA FLASH** e a estabilização liga. Nas próximas vezes a calibração carrega da flash.

### No uso
- OLED: linha 1 `ESTAB ON` (e `+PRED` quando a predição está ligada), linha 2 a classe da IA, linha 3 a força da
  pegada (BAIXA < 8 %, MÉDIA 8 a 30 %, ALTA ≥ 30 %), linha 4 uma barra de força ou a falha ativa.
- LED do Pico: piscando a 1 Hz = normal; 5 Hz = modo seguro; aceso fixo = travou antes do FreeRTOS.
- Terminal USB (115200): `ajuda`, `status`, `stream on|off`, `recalibrar`, `inverter roll|pitch`, `ai`, entre outros.

## Avisos de segurança e limitações conhecidas
- O FSR e o OLED estão ligados no **5 V** nesta versão da PCB. Um aperto forte pode levar o GP26 acima de 3,3 V.
  Próxima revisão: FSR no 3V3 com resistor de 47 kΩ.
- Os capacitores de desacoplamento dos servos (1000 µF / 16 V low-ESR + 100 nF por servo) foram dimensionados mas
  **não foram soldados** neste protótipo.
- O conector do MPU6050 na PCB usa um footprint de 4 pinos reaproveitado (aparece como "ULTRASONIC1" no esquema).
- A IA foi treinada só com dados sintéticos; ainda não foi validada com dados gravados na colher.
- O talher corrige a inclinação da colher (roll e pitch). Rotação na horizontal (yaw) e o deslocamento do braço não são
  corrigidos.
