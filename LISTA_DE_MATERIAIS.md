# Lista de materiais

| Ref. | Item | Qtd. | Observação |
|---|---|---|---|
| U1 | Raspberry Pi Pico (RP2040) | 1 | encaixado na PCB |
| - | Módulo MPU6050 (GY-521), acelerômetro + giroscópio, I2C | 1 | endereço 0x68, conector de 4 pinos na PCB |
| U2 | Sensor de força FSR 7,5 mm | 1 | no cabo, onde a mão segura |
| R1 | Resistor 10 kΩ, 1/4 W | 1 | divisor do FSR (próxima revisão: 47 kΩ com FSR no 3V3) |
| - | Display OLED 0,91" 128x32, SSD1306, I2C | 1 | endereço 0x3C |
| P1, P2 | Servo MG90S (engrenagem metálica) | 2 | P1 = pitch (GP19), P2 = roll (GP20) |
| D2 | Diodo Schottky | 1 | 5 V da fonte para o VSYS do Pico |
| SW1 | Chave liga/desliga | 1 | corta o 5 V |
| - | Conectores e barras de pinos | - | servos, MPU6050, OLED, FSR, alimentação |
| - | PCB própria (face simples) | 1 | Gerbers em `hardware/gerber/` |
| - | Fonte 5 V, ≥ 3 A | 1 | protótipo de bancada |
| - | Filamento para impressão 3D (PLA) | - | corpo do cabo, suporte dos servos, acoplador e colher (`cad/stl/`) |
| C1, C2 | Capacitor eletrolítico 1000 µF / 16 V low-ESR + cerâmico 100 nF | 2 + 2 | **recomendado, não montado** neste protótipo |

**Custo estimado do protótipo:** cerca de R$ 264 (estimativa da equipe).

**Versão portátil (projetada, não montada):** bateria LiPo 2S (7,4 V) + regulador buck 5 V ≥ 3 A, cerca de R$ 82 a
mais (total ≈ R$ 346). Uma célula só (3,0 a 4,2 V) fica abaixo da faixa do MG90S (4,8 a 6 V).
