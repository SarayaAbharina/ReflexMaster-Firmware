# Reflex Master — Firmware PCB STM32F401CCU6 (CMSIS)

Repositori program *firmware* untuk Tugas Besar Research Group **RnEST Laboratory** (S1 Teknik Komputer, Universitas Telkom): **Perancangan dan Implementasi PCB “Reflex Master” Berbasis STM32 Blackpill dengan Antarmuka Visual-Audio**.

- **Penyusun:** Saraya Abharina (`101032400191`) — Kelas `TK-48-04`
- **Mikrokontroler:** STM32F401CCU6 (*Blackpill*), HSI 16 MHz
- **Metode Pemrograman:** Tingkat Register (CMSIS, tanpa HAL & tanpa PWM)
- **Desain PCB:** KiCad E.D.A. 10.0.6, 2 layer FR-4 (75,6 × 80 mm)

## Pemetaan Pin

| Pin STM32 | Net | Komponen | Mode |
| :--- | :--- | :--- | :--- |
| `PA1`–`PA4` | `SW1`–`SW4` | 4× *Push Button Tactile* | Input (EXTI1–4, *Internal Pull-Up*, *Active-LOW*) |
| `PA5`, `PA6`, `PA7`, `PB0` | `LED1`–`LED4` | 4× LED (Merah, Kuning, Hijau, Biru) + R 220 Ω | Output (GPIO Push-Pull) |
| `PB1` | `BUZZER` | *Buzzer* Pasif | Output (GPIO *Toggle*, tanpa PWM) |
| `PB8`, `PB9` | `CLK`, `DIO` | Modul *Display* 7-Segmen TM1637 | GPIO 2-Wire |
| `PA9`, `PA10` | `TX`, `RX` | USB-to-TTL CH340 (eksternal) | `USART1` (9600 bps, 8N1) |

## Aturan Permainan (3 Level)
- **Level 1:** Target 7 LED acak dalam 14,0 detik
- **Level 2:** Target 10 LED acak dalam 10,0 detik
- **Level 3:** Target 15 LED acak dalam 7,5 detik
- Setiap respons benar menambah **+10 poin**; menyelesaikan Level 1–3 = **MENANG**, sedangkan salah tombol atau waktu habis = **GAME OVER**.

## Struktur File
- `main.c` — Seluruh program *firmware* berbasis CMSIS lengkap dengan komentar dokumentasi pada setiap fungsi (`RCC_Init`, `GPIO_Init`, `USART1_Init`, driver TM1637, `TIM2`/`TIM3`, `EXTI1`–`EXTI4`, `Buzzer_Tone`, melodi, PRNG, *self-test*, dan FSM utama).
