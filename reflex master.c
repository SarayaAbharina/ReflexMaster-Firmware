/* ============================================================================
 * PROYEK   : REFLEX MASTER CHALLENGE (STM32F401CCU6 / STM32F411CEU6)
 * METODE   : Register-Level Programming (CMSIS, Tanpa HAL & Tanpa PWM)
 * CLOCK    : HSI 16 MHz (SYSCLK = AHB = APB1 = APB2 = 16 MHz)
 * ATURAN   :
 *   - Level 1 : Target  7 LED (Acak) dalam batas waktu 14.0 detik
 *   - Level 2 : Target 10 LED (Acak) dalam batas waktu 10.0 detik
 *   - Level 3 : Target 15 LED (Acak) dalam batas waktu  7.5 detik
 *   - Tanpa batas skor: menyelesaikan semua target Level 1-3 = MENANG
 *   - Waktu tiap level tampil di 7-Segment & Serial Monitor (langsung berubah
 *     saat naik level); skor akhir tampil di 7-Segment saat Menang/Game Over
 * PINOUT SESUAI SKEMATIK:
 *   - SW1-SW4       : PA1, PA2, PA3, PA4 (EXTI1-4, Active-LOW, Pull-Up)
 *   - LED1-LED4     : PA5 (Merah), PA6 (Kuning), PA7 (Hijau), PB0 (Biru)
 *   - BUZZER PASIF  : PB1 (dan opsional PB10 jika BUZZER_MODE_2PIN = 1)
 *   - TM1637        : PB8 (CLK), PB9 (DIO)
 *   - USB to TTL    : PA9 (USART1_TX), PA10 (USART1_RX) [9600 bps, 8N1]
 * ============================================================================ */

#include "stm32f4xx.h"
#include <stdint.h>

/* 0 = Normal (PB1 & GND, atau pakai transistor ke 5V)
 * 1 = Penguat Volume 2x (pindahkan kaki '-' buzzer dari GND ke pin PB10) */
#define BUZZER_MODE_2PIN    0

/* Parameter Debouncing & Permainan */
#define DEBOUNCE_PRESS_MS   5U
#define DEBOUNCE_RELEASE_MS 10U
#define INTER_ROUND_MS      35U
#define POINTS_PER_HIT      10U
#define MAX_LEVEL           3U

/* Frekuensi Nada Diturunkan Seperti Sebelumnya (392 Hz - 1319 Hz) */
#define NOTE_G4             392U
#define NOTE_B4             494U
#define NOTE_C5             523U
#define NOTE_D5             587U
#define NOTE_E5             659U
#define NOTE_G5             784U
#define NOTE_A5             880U
#define NOTE_C6             1047U
#define NOTE_E6             1319U

typedef enum {
    STATE_IDLE = 0,
    STATE_PREPARE_ROUND,
    STATE_WAIT_RESPONSE,
    STATE_INTER_ROUND,
    STATE_GAME_OVER
} GameState_t;

typedef enum {
    BTN_RELEASED = 0,
    BTN_DEBOUNCING,
    BTN_PRESSED
} DebounceState_t;

/* Variabel Global Volatile (ISR <-> Main Loop) */
volatile uint32_t ms_tick = 0;

volatile DebounceState_t btn_state[4] = {
    BTN_RELEASED, BTN_RELEASED, BTN_RELEASED, BTN_RELEASED
};
volatile uint8_t  btn_stable_cnt[4] = {0, 0, 0, 0};
volatile uint32_t btn_capture_ts[4] = {0, 0, 0, 0};

volatile uint8_t  btn_valid_flag = 0;
volatile uint8_t  btn_valid_id   = 0;
volatile uint32_t btn_valid_ts   = 0;

/* Mapping nomor pin tombol pada Port A: SW1=PA1, SW2=PA2, SW3=PA3, SW4=PA4 */
static const uint8_t SW_PIN_NUM[4] = {1U, 2U, 3U, 4U};

/* Nada berbeda untuk tiap LED/Tombol saat benar */
static const uint16_t LED_TONES[4] = {NOTE_C5, NOTE_D5, NOTE_E5, NOTE_G5};

/* Pola 7-Segment TM1637 (angka 0-9) */
static const uint8_t DIGIT_MAP[10] = {
    0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F
};
#define SEG_BLANK  0x00U
#define SEG_DASH   0x40U

/* Konfigurasi 3 Level: Target jumlah LED & Batas waktu (ms) */
static const uint8_t  LEVEL_TARGET_HITS[MAX_LEVEL] = {7U, 10U, 15U};
static const uint32_t LEVEL_TIME_MS[MAX_LEVEL]     = {14000U, 10000U, 7500U};

static uint32_t rng_state = 0x12345678U;

/* ============================================================================
 * 1. KONFIGURASI RCC (HSI 16 MHz & Enable Clock Periferal)
 * ============================================================================ */
void RCC_Init(void) {
    RCC->CR |= RCC_CR_HSION;
    while ((RCC->CR & RCC_CR_HSIRDY) == 0U);

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN  | RCC_APB1ENR_TIM3EN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN | RCC_APB2ENR_SYSCFGEN;

    (void)RCC->AHB1ENR;
    (void)RCC->APB2ENR;
}

/* ============================================================================
 * 2. KONFIGURASI GPIO (LED, Tombol, Buzzer PB1[/PB10], TM1637, USART1)
 * ============================================================================ */
void GPIO_Init(void) {
    /* --- 1. Tombol Input + Internal Pull-Up: PA1, PA2, PA3, PA4 --- */
    GPIOA->MODER &= ~((3U << 2) | (3U << 4) | (3U << 6) | (3U << 8));
    GPIOA->PUPDR &= ~((3U << 2) | (3U << 4) | (3U << 6) | (3U << 8));
    GPIOA->PUPDR |=  ((1U << 2) | (1U << 4) | (1U << 6) | (1U << 8));

    /* --- 2. LED1-3 Output Push-Pull: PA5 (Merah), PA6 (Kuning), PA7 (Hijau) --- */
    GPIOA->MODER  &= ~((3U << 10) | (3U << 12) | (3U << 14));
    GPIOA->MODER  |=  ((1U << 10) | (1U << 12) | (1U << 14));
    GPIOA->OTYPER &= ~((1U << 5)  | (1U << 6)  | (1U << 7));
    GPIOA->PUPDR  &= ~((3U << 10) | (3U << 12) | (3U << 14));

    /* --- 3. LED4 Biru (PB0) & Buzzer Pasif (PB1): Output Push-Pull --- */
    GPIOB->MODER   &= ~((3U << 0) | (3U << 2));
    GPIOB->MODER   |=  ((1U << 0) | (1U << 2));
    GPIOB->OTYPER  &= ~((1U << 0) | (1U << 1));
    GPIOB->PUPDR   &= ~((3U << 0) | (3U << 2));
    GPIOB->OSPEEDR |=  (3U << 2);                 /* Very High Speed pada PB1 */

#if BUZZER_MODE_2PIN
    /* Pin PB10 sebagai pasangan Push-Pull Buzzer (tegangan 2x lipat) */
    GPIOB->MODER   &= ~(3U << 20);
    GPIOB->MODER   |=  (1U << 20);
    GPIOB->OTYPER  &= ~(1U << 10);
    GPIOB->PUPDR   &= ~(3U << 20);
    GPIOB->OSPEEDR |=  (3U << 20);
    GPIOB->BSRR     =  (1U << (10 + 16));
#endif

    /* Matikan semua LED dan Buzzer saat awal */
    GPIOA->BSRR = (1U << (5 + 16)) | (1U << (6 + 16)) | (1U << (7 + 16));
    GPIOB->BSRR = (1U << (0 + 16)) | (1U << (1 + 16));

    /* --- 4. TM1637 7-Segment: PB8 (CLK) & PB9 (DIO) --- */
    GPIOB->MODER  &= ~((3U << 16) | (3U << 18));
    GPIOB->MODER  |=  ((1U << 16) | (1U << 18));
    GPIOB->OTYPER &= ~((1U << 8)  | (1U << 9));
    GPIOB->PUPDR  &= ~((3U << 16) | (3U << 18));
    GPIOB->PUPDR  |=  (1U << 18);                 /* Pull-Up pada PB9 (ACK) */
    GPIOB->BSRR    =  (1U << 8) | (1U << 9);      /* Idle HIGH */

    /* --- 5. USART1 pada PA9 (TX) & PA10 (RX), AF07 --- */
    GPIOA->MODER  &= ~((3U << 18) | (3U << 20));
    GPIOA->MODER  |=  ((2U << 18) | (2U << 20));
    GPIOA->AFR[1] &= ~((0xFU << 4) | (0xFU << 8));
    GPIOA->AFR[1] |=  ((7U << 4)  | (7U << 8));
}

/* ============================================================================
 * 3. KOMUNIKASI SERIAL (USART1 9600 bps & Driver TM1637 PB8/PB9)
 * ============================================================================ */
void USART1_Init(void) {
    USART1->BRR = 0x0683U;                        /* 16 MHz / (16 * 9600) */
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

void UART1_SendChar(char c) {
    while ((USART1->SR & USART_SR_TXE) == 0U);
    USART1->DR = (uint8_t)c;
}

void UART1_SendString(const char *str) {
    while (*str != '\0') {
        UART1_SendChar(*str++);
    }
}

void UART1_SendUint(uint32_t val) {
    char buf[12];
    int i = 0;
    if (val == 0U) {
        UART1_SendChar('0');
        return;
    }
    while (val > 0U && i < 11) {
        buf[i++] = (char)('0' + (val % 10U));
        val /= 10U;
    }
    while (i > 0) {
        UART1_SendChar(buf[--i]);
    }
}

void UART1_SendTenths(uint32_t tenths) {
    UART1_SendUint(tenths / 10U);
    UART1_SendChar('.');
    UART1_SendUint(tenths % 10U);
}

void delay_us(uint32_t us) {
    uint32_t start = TIM2->CNT;
    while ((TIM2->CNT - start) < us);
}

static void tm_dio_output(void) {
    GPIOB->MODER &= ~(3U << 18);
    GPIOB->MODER |=  (1U << 18);
}

static void tm_dio_input(void) {
    GPIOB->MODER &= ~(3U << 18);
}

static void tm_start(void) {
    tm_dio_output();
    GPIOB->BSRR = (1U << 9) | (1U << 8);
    delay_us(5U);
    GPIOB->BSRR = (1U << (9 + 16));
    delay_us(5U);
    GPIOB->BSRR = (1U << (8 + 16));
}

static void tm_stop(void) {
    tm_dio_output();
    GPIOB->BSRR = (1U << (8 + 16));
    delay_us(5U);
    GPIOB->BSRR = (1U << (9 + 16));
    delay_us(5U);
    GPIOB->BSRR = (1U << 8);
    delay_us(5U);
    GPIOB->BSRR = (1U << 9);
}

static void tm_write_byte(uint8_t b) {
    tm_dio_output();
    for (uint8_t i = 0; i < 8U; i++) {
        GPIOB->BSRR = (1U << (8 + 16));
        delay_us(5U);
        if (b & 0x01U) {
            GPIOB->BSRR = (1U << 9);
        } else {
            GPIOB->BSRR = (1U << (9 + 16));
        }
        delay_us(5U);
        GPIOB->BSRR = (1U << 8);
        delay_us(5U);
        b >>= 1;
    }
    GPIOB->BSRR = (1U << (8 + 16));
    tm_dio_input();
    delay_us(5U);
    GPIOB->BSRR = (1U << 8);
    delay_us(5U);
    GPIOB->BSRR = (1U << (8 + 16));
    tm_dio_output();
}

void TM1637_DisplayRaw(uint8_t d0, uint8_t d1, uint8_t d2, uint8_t d3) {
    tm_start();
    tm_write_byte(0x40U);
    tm_stop();

    tm_start();
    tm_write_byte(0xC0U);
    tm_write_byte(d0);
    tm_write_byte(d1);
    tm_write_byte(d2);
    tm_write_byte(d3);
    tm_stop();

    tm_start();
    tm_write_byte(0x8FU);
    tm_stop();
}

void TM1637_DisplayNumber(uint16_t num) {
    if (num > 9999U) num = 9999U;
    uint8_t d0 = (num >= 1000U) ? DIGIT_MAP[(num / 1000U) % 10U] : SEG_BLANK;
    uint8_t d1 = (num >= 100U)  ? DIGIT_MAP[(num / 100U) % 10U]  : SEG_BLANK;
    uint8_t d2 = (num >= 10U)   ? DIGIT_MAP[(num / 10U) % 10U]   : SEG_BLANK;
    uint8_t d3 = DIGIT_MAP[num % 10U];
    TM1637_DisplayRaw(d0, d1, d2, d3);
}

/* Format SS:d0 (contoh: 14:00, 10:00, 07:50, 00:00) */
void TM1637_DisplayTenths(uint32_t total_tenths) {
    if (total_tenths > 999U) total_tenths = 999U;
    uint8_t secs   = (uint8_t)(total_tenths / 10U);
    uint8_t tenths = (uint8_t)(total_tenths % 10U);

    uint8_t d0 = DIGIT_MAP[(secs / 10U) % 10U];
    uint8_t d1 = DIGIT_MAP[secs % 10U] | 0x80U;
    uint8_t d2 = DIGIT_MAP[tenths];
    uint8_t d3 = DIGIT_MAP[0];
    TM1637_DisplayRaw(d0, d1, d2, d3);
}

/* ============================================================================
 * 4. KONFIGURASI TIMER (TIM2 1 us & TIM3 Tick 1 ms)
 * ============================================================================ */
void TIM2_Init(void) {
    TIM2->PSC = 15U;
    TIM2->ARR = 0xFFFFFFFFU;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->CR1 |= TIM_CR1_CEN;
}

void TIM3_Init(void) {
    TIM3->PSC  = 15U;
    TIM3->ARR  = 999U;
    TIM3->EGR  = TIM_EGR_UG;
    TIM3->SR   = 0U;
    TIM3->DIER |= TIM_DIER_UIE;
    TIM3->CR1  |= TIM_CR1_CEN;

    NVIC_SetPriority(TIM3_IRQn, 2U);
    NVIC_EnableIRQ(TIM3_IRQn);
}

/* ============================================================================
 * 5. KONFIGURASI EXTI DAN NVIC (Tombol PA1, PA2, PA3, PA4)
 * ============================================================================ */
void EXTI_Init(void) {
    SYSCFG->EXTICR[0] &= ~((0xFU << 4) | (0xFU << 8) | (0xFU << 12));
    SYSCFG->EXTICR[1] &= ~(0xFU << 0);

    uint32_t mask = (1U << 1) | (1U << 2) | (1U << 3) | (1U << 4);
    EXTI->FTSR |=  mask;
    EXTI->RTSR &= ~mask;
    EXTI->PR    =  mask;
    EXTI->IMR  |=  mask;

    NVIC_SetPriority(EXTI1_IRQn, 1U);
    NVIC_SetPriority(EXTI2_IRQn, 1U);
    NVIC_SetPriority(EXTI3_IRQn, 1U);
    NVIC_SetPriority(EXTI4_IRQn, 1U);

    NVIC_EnableIRQ(EXTI1_IRQn);
    NVIC_EnableIRQ(EXTI2_IRQn);
    NVIC_EnableIRQ(EXTI3_IRQn);
    NVIC_EnableIRQ(EXTI4_IRQn);
}

/* ============================================================================
 * 6. INTERRUPT SERVICE ROUTINES (EXTI1..4 & TIM3)
 * ============================================================================ */
static inline void EXTI_CaptureButton(uint8_t idx) {
    if (btn_state[idx] == BTN_RELEASED) {
        btn_capture_ts[idx] = TIM2->CNT;
        btn_stable_cnt[idx] = 0U;
        btn_state[idx]      = BTN_DEBOUNCING;
    }
}

void EXTI1_IRQHandler(void) {
    if (EXTI->PR & (1U << 1)) {
        EXTI->PR = (1U << 1);
        EXTI_CaptureButton(0U);
    }
}

void EXTI2_IRQHandler(void) {
    if (EXTI->PR & (1U << 2)) {
        EXTI->PR = (1U << 2);
        EXTI_CaptureButton(1U);
    }
}

void EXTI3_IRQHandler(void) {
    if (EXTI->PR & (1U << 3)) {
        EXTI->PR = (1U << 3);
        EXTI_CaptureButton(2U);
    }
}

void EXTI4_IRQHandler(void) {
    if (EXTI->PR & (1U << 4)) {
        EXTI->PR = (1U << 4);
        EXTI_CaptureButton(3U);
    }
}

void TIM3_IRQHandler(void) {
    if (TIM3->SR & TIM_SR_UIF) {
        TIM3->SR &= ~TIM_SR_UIF;
        ms_tick++;

        for (uint8_t i = 0; i < 4U; i++) {
            uint8_t is_low = ((GPIOA->IDR & (1U << SW_PIN_NUM[i])) == 0U);

            if (btn_state[i] == BTN_RELEASED) {
                if (is_low) {
                    btn_capture_ts[i] = TIM2->CNT;
                    btn_stable_cnt[i] = 1U;
                    btn_state[i]      = BTN_DEBOUNCING;
                }
            } else if (btn_state[i] == BTN_DEBOUNCING) {
                if (is_low) {
                    btn_stable_cnt[i]++;
                    if (btn_stable_cnt[i] >= DEBOUNCE_PRESS_MS) {
                        btn_state[i]      = BTN_PRESSED;
                        btn_stable_cnt[i] = 0U;
                        if (btn_valid_flag == 0U) {
                            btn_valid_id   = i;
                            btn_valid_ts   = btn_capture_ts[i];
                            btn_valid_flag = 1U;
                        }
                    }
                } else {
                    btn_state[i]      = BTN_RELEASED;
                    btn_stable_cnt[i] = 0U;
                }
            } else if (btn_state[i] == BTN_PRESSED) {
                if (!is_low) {
                    btn_stable_cnt[i]++;
                    if (btn_stable_cnt[i] >= DEBOUNCE_RELEASE_MS) {
                        btn_state[i]      = BTN_RELEASED;
                        btn_stable_cnt[i] = 0U;
                    }
                } else {
                    btn_stable_cnt[i] = 0U;
                }
            }
        }
    }
}

/* ============================================================================
 * FUNGSI BANTU (LED, Buzzer Pasif Nada Rendah + Opsi 2-Pin, Melodi, PRNG)
 * ============================================================================ */
void delay_ms(uint32_t ms) {
    uint32_t start = ms_tick;
    while ((ms_tick - start) < ms);
}

void LED_Set(uint8_t idx, uint8_t on) {
    if (idx == 0U) {
        GPIOA->BSRR = on ? (1U << 5) : (1U << (5 + 16));
    } else if (idx == 1U) {
        GPIOA->BSRR = on ? (1U << 6) : (1U << (6 + 16));
    } else if (idx == 2U) {
        GPIOA->BSRR = on ? (1U << 7) : (1U << (7 + 16));
    } else if (idx == 3U) {
        GPIOB->BSRR = on ? (1U << 0) : (1U << (0 + 16));
    }
}

void LED_AllOn(void) {
    GPIOA->BSRR = (1U << 5) | (1U << 6) | (1U << 7);
    GPIOB->BSRR = (1U << 0);
}

void LED_AllOff(void) {
    GPIOA->BSRR = (1U << (5 + 16)) | (1U << (6 + 16)) | (1U << (7 + 16));
    GPIOB->BSRR = (1U << (0 + 16));
}

/* Pembangkit nada Buzzer Pasif (mendukung mode 1-pin PB1 & mode 2-pin PB1+PB10) */
void Buzzer_Tone(uint16_t freq_hz, uint32_t duration_ms) {
    if (duration_ms == 0U) return;
    if (freq_hz == 0U) {
#if BUZZER_MODE_2PIN
        GPIOB->BSRR = (1U << (1 + 16)) | (1U << (10 + 16));
#else
        GPIOB->BSRR = (1U << (1 + 16));
#endif
        delay_ms(duration_ms);
        return;
    }

    uint32_t half_period_us = 500000U / freq_hz;
    uint32_t start_ms = ms_tick;

    while ((ms_tick - start_ms) < duration_ms) {
#if BUZZER_MODE_2PIN
        GPIOB->BSRR = (1U << 1) | (1U << (10 + 16));   /* PB1 HIGH, PB10 LOW */
        delay_us(half_period_us);
        GPIOB->BSRR = (1U << (1 + 16)) | (1U << 10);   /* PB1 LOW,  PB10 HIGH */
        delay_us(half_period_us);
#else
        GPIOB->BSRR = (1U << 1);                       /* PB1 HIGH */
        delay_us(half_period_us);
        GPIOB->BSRR = (1U << (1 + 16));                /* PB1 LOW */
        delay_us(half_period_us);
#endif
    }

#if BUZZER_MODE_2PIN
    GPIOB->BSRR = (1U << (1 + 16)) | (1U << (10 + 16));
#else
    GPIOB->BSRR = (1U << (1 + 16));
#endif
}

/* Melodi Mulai Game */
void Melody_Start(void) {
    const uint16_t notes[4] = {NOTE_G4, NOTE_B4, NOTE_D5, NOTE_G5};
    const uint16_t durs[4]  = {70U, 70U, 70U, 140U};
    for (uint8_t i = 0; i < 4U; i++) {
        Buzzer_Tone(notes[i], durs[i]);
        delay_ms(20U);
    }
}

/* Melodi Naik Level */
void Melody_LevelUp(void) {
    Buzzer_Tone(NOTE_A5, 65U);
    delay_ms(20U);
    Buzzer_Tone(NOTE_C6, 65U);
    delay_ms(20U);
    Buzzer_Tone(NOTE_E6, 130U);
}

/* Melodi KALAH (Game Over / Salah Tombol / Waktu Habis) */
void Melody_Lose(void) {
    const uint16_t notes[4] = {NOTE_E5, NOTE_D5, NOTE_C5, NOTE_G4};
    const uint16_t durs[4]  = {140U, 140U, 140U, 380U};
    for (uint8_t i = 0; i < 4U; i++) {
        LED_AllOn();
        Buzzer_Tone(notes[i], durs[i]);
        LED_AllOff();
        delay_ms(55U);
    }
}

/* Melodi MENANG (Semua target Level 1-3 terpenuhi) */
void Melody_Win(void) {
    const uint16_t notes[6] = {NOTE_C5, NOTE_E5, NOTE_G5, NOTE_C6, NOTE_G5, NOTE_C6};
    const uint16_t durs[6]  = {100U, 100U, 100U, 220U, 100U, 380U};
    for (uint8_t i = 0; i < 6U; i++) {
        LED_AllOff();
        if (i == 5U) {
            LED_AllOn();
        } else {
            LED_Set(i & 0x03U, 1U);
        }
        Buzzer_Tone(notes[i], durs[i]);
        delay_ms(40U);
    }
    LED_AllOff();
}

uint8_t Random_LED(uint8_t last_led) {
    if (rng_state == 0U) rng_state = 0xA5A5A5A5U;
    rng_state ^= (rng_state << 13);
    rng_state ^= (rng_state >> 17);
    rng_state ^= (rng_state << 5);
    uint8_t next = (uint8_t)(rng_state & 0x03U);
    if (last_led < 4U && next == last_led) {
        next = (next + 1U) & 0x03U;
    }
    return next;
}

uint8_t Fetch_ButtonEvent(uint8_t *id_out, uint32_t *ts_out) {
    uint8_t has_event = 0U;
    __disable_irq();
    if (btn_valid_flag) {
        *id_out        = btn_valid_id;
        *ts_out        = btn_valid_ts;
        btn_valid_flag = 0U;
        has_event      = 1U;
    }
    __enable_irq();
    return has_event;
}

void Hardware_SelfTest(void) {
    TM1637_DisplayNumber(8888U);
    for (uint8_t i = 0; i < 4U; i++) {
        LED_Set(i, 1U);
        Buzzer_Tone(LED_TONES[i], 90U);
        delay_ms(70U);
        LED_Set(i, 0U);
        delay_ms(40U);
    }
}

/* ============================================================================
 * 7. PROGRAM UTAMA & STATE MACHINE (3 Level Berbasis Target LED & Waktu)
 * ============================================================================ */
int main(void) {
    RCC_Init();
    GPIO_Init();
    TIM2_Init();
    TIM3_Init();
    USART1_Init();
    EXTI_Init();

    Hardware_SelfTest();

    GameState_t state = STATE_IDLE;
    uint16_t score = 0U;
    uint8_t  level = 1U;
    uint8_t  level_hits = 0U;
    uint16_t total_hits = 0U;
    uint8_t  target_led = 0xFFU;

    uint32_t level_start_ms   = 0U;
    uint32_t level_limit_ms   = LEVEL_TIME_MS[0];
    uint32_t last_disp_tenths = 0xFFFFFFFFU;
    uint32_t last_uart_tenths = 0xFFFFFFFFU;

    uint32_t cnt_start_us      = 0U;
    uint32_t inter_start_ms    = 0U;
    uint32_t total_reaction_us = 0U;

    uint8_t  pressed_id = 0U;
    uint32_t pressed_ts = 0U;

    Fetch_ButtonEvent(&pressed_id, &pressed_ts);

    TM1637_DisplayTenths(LEVEL_TIME_MS[0] / 100U);   /* Tampil awal 14:00 */
    UART1_SendString("\r\n========================================\r\n");
    UART1_SendString("        REFLEX MASTER READY (3 LVL)     \r\n");
    UART1_SendString("========================================\r\n");
    UART1_SendString("Level 1 :  7 LED (Acak) | Batas 14.0 dtk\r\n");
    UART1_SendString("Level 2 : 10 LED (Acak) | Batas 10.0 dtk\r\n");
    UART1_SendString("Level 3 : 15 LED (Acak) | Batas  7.5 dtk\r\n");
    UART1_SendString("Selesaikan semua target untuk MENANG!\r\n");
    UART1_SendString("Tekan SW1-SW4 untuk mulai...\r\n");

    while (1) {
        if (state == STATE_PREPARE_ROUND ||
            state == STATE_WAIT_RESPONSE ||
            state == STATE_INTER_ROUND) {

            uint32_t elapsed_ms = ms_tick - level_start_ms;

            if (elapsed_ms >= level_limit_ms) {
                LED_AllOff();
                TM1637_DisplayTenths(0U);

                UART1_SendString("\r\n[GAME OVER - WAKTU LEVEL ");
                UART1_SendUint(level);
                UART1_SendString(" HABIS]\r\n");
                UART1_SendString("Progres Level: ");
                UART1_SendUint(level_hits);
                UART1_SendChar('/');
                UART1_SendUint(LEVEL_TARGET_HITS[level - 1U]);
                UART1_SendString(" LED | Skor Akhir: ");
                UART1_SendUint(score);
                UART1_SendString(" | Avg Reaksi: ");
                UART1_SendUint(total_hits ? (total_reaction_us / total_hits / 1000U) : 0U);
                UART1_SendString(" ms\r\n");
                UART1_SendString("Tekan SW1-SW4 untuk main lagi...\r\n");

                Melody_Lose();
                TM1637_DisplayNumber(score);
                Fetch_ButtonEvent(&pressed_id, &pressed_ts);
                state = STATE_GAME_OVER;
            } else {
                uint32_t rem_ms     = level_limit_ms - elapsed_ms;
                uint32_t rem_tenths = (rem_ms + 99U) / 100U;

                if (rem_tenths != last_disp_tenths) {
                    last_disp_tenths = rem_tenths;
                    TM1637_DisplayTenths(rem_tenths);
                }

                if ((rem_tenths % 10U == 0U) && (rem_tenths != last_uart_tenths)) {
                    last_uart_tenths = rem_tenths;
                    UART1_SendString("[WAKTU] Lvl ");
                    UART1_SendUint(level);
                    UART1_SendString(" | Sisa: ");
                    UART1_SendTenths(rem_tenths);
                    UART1_SendString(" dtk | Progres: ");
                    UART1_SendUint(level_hits);
                    UART1_SendChar('/');
                    UART1_SendUint(LEVEL_TARGET_HITS[level - 1U]);
                    UART1_SendString(" | Skor: ");
                    UART1_SendUint(score);
                    UART1_SendString("\r\n");
                }
            }
        }

        switch (state) {
            case STATE_IDLE:
                if (Fetch_ButtonEvent(&pressed_id, &pressed_ts)) {
                    rng_state ^= (pressed_ts ^ (ms_tick << 16));
                    score = 0U;
                    level = 1U;
                    level_hits = 0U;
                    total_hits = 0U;
                    total_reaction_us = 0U;
                    target_led = 0xFFU;

                    level_limit_ms   = LEVEL_TIME_MS[0];
                    last_disp_tenths = level_limit_ms / 100U;
                    last_uart_tenths = level_limit_ms / 100U;
                    TM1637_DisplayTenths(last_disp_tenths);

                    UART1_SendString("\r\n[START] LEVEL 1 MULAI | Target: ");
                    UART1_SendUint(LEVEL_TARGET_HITS[0]);
                    UART1_SendString(" LED | Waktu: ");
                    UART1_SendTenths(last_disp_tenths);
                    UART1_SendString(" dtk\r\n");

                    Melody_Start();
                    Fetch_ButtonEvent(&pressed_id, &pressed_ts);

                    level_start_ms = ms_tick;
                    state = STATE_PREPARE_ROUND;
                }
                break;

            case STATE_PREPARE_ROUND:
                target_led = Random_LED(target_led);

                LED_AllOff();
                LED_Set(target_led, 1U);
                cnt_start_us = TIM2->CNT;
                state = STATE_WAIT_RESPONSE;
                break;

            case STATE_WAIT_RESPONSE:
                if (Fetch_ButtonEvent(&pressed_id, &pressed_ts)) {
                    LED_AllOff();

                    if (pressed_id == target_led) {
                        uint32_t dt_us = pressed_ts - cnt_start_us;
                        uint32_t el_ms = ms_tick - level_start_ms;
                        uint32_t cur_rem_tenths = (el_ms < level_limit_ms)
                                                  ? ((level_limit_ms - el_ms + 99U) / 100U)
                                                  : 0U;

                        score += POINTS_PER_HIT;
                        level_hits++;
                        total_hits++;
                        total_reaction_us += dt_us;

                        UART1_SendString("[HIT] SW");
                        UART1_SendUint((uint32_t)pressed_id + 1U);
                        UART1_SendString(" | Lvl ");
                        UART1_SendUint(level);
                        UART1_SendString(" (");
                        UART1_SendUint(level_hits);
                        UART1_SendChar('/');
                        UART1_SendUint(LEVEL_TARGET_HITS[level - 1U]);
                        UART1_SendString(") | Skor: ");
                        UART1_SendUint(score);
                        UART1_SendString(" | Reaksi: ");
                        UART1_SendUint(dt_us / 1000U);
                        UART1_SendString(" ms | Sisa: ");
                        UART1_SendTenths(cur_rem_tenths);
                        UART1_SendString(" dtk\r\n");

                        if (level_hits >= LEVEL_TARGET_HITS[level - 1U]) {
                            if (level >= MAX_LEVEL) {
                                TM1637_DisplayNumber(score);

                                UART1_SendString("\r\n========================================\r\n");
                                UART1_SendString("     [MENANG!] SEMUA LEVEL SELESAI!     \r\n");
                                UART1_SendString("========================================\r\n");
                                UART1_SendString("Total LED: ");
                                UART1_SendUint(total_hits);
                                UART1_SendString(" | Skor Akhir: ");
                                UART1_SendUint(score);
                                UART1_SendString(" | Sisa Waktu Lvl 3: ");
                                UART1_SendTenths(cur_rem_tenths);
                                UART1_SendString(" dtk | Avg Reaksi: ");
                                UART1_SendUint(total_reaction_us / total_hits / 1000U);
                                UART1_SendString(" ms\r\n");
                                UART1_SendString("Tekan SW1-SW4 untuk main lagi...\r\n");

                                Melody_Win();
                                Fetch_ButtonEvent(&pressed_id, &pressed_ts);
                                state = STATE_GAME_OVER;
                            } else {
                                level++;
                                level_hits       = 0U;
                                level_limit_ms   = LEVEL_TIME_MS[level - 1U];
                                last_disp_tenths = level_limit_ms / 100U;
                                last_uart_tenths = level_limit_ms / 100U;

                                TM1637_DisplayTenths(last_disp_tenths);

                                UART1_SendString("\r\n>>> NAIK KE LEVEL ");
                                UART1_SendUint(level);
                                UART1_SendString("! Target: ");
                                UART1_SendUint(LEVEL_TARGET_HITS[level - 1U]);
                                UART1_SendString(" LED | Waktu Baru: ");
                                UART1_SendTenths(last_disp_tenths);
                                UART1_SendString(" dtk <<<\r\n");

                                Melody_LevelUp();
                                Fetch_ButtonEvent(&pressed_id, &pressed_ts);

                                level_start_ms = ms_tick;
                                inter_start_ms = ms_tick;
                                state = STATE_INTER_ROUND;
                            }
                        } else {
                            Buzzer_Tone(LED_TONES[pressed_id], 45U);
                            inter_start_ms = ms_tick;
                            state = STATE_INTER_ROUND;
                        }
                    } else {
                        TM1637_DisplayNumber(score);

                        UART1_SendString("\r\n[GAME OVER - SALAH TOMBOL] Tekan SW");
                        UART1_SendUint((uint32_t)pressed_id + 1U);
                        UART1_SendString(" (Target LED");
                        UART1_SendUint((uint32_t)target_led + 1U);
                        UART1_SendString(")\r\nLevel: ");
                        UART1_SendUint(level);
                        UART1_SendString(" (");
                        UART1_SendUint(level_hits);
                        UART1_SendChar('/');
                        UART1_SendUint(LEVEL_TARGET_HITS[level - 1U]);
                        UART1_SendString(") | Skor Akhir: ");
                        UART1_SendUint(score);
                        UART1_SendString(" | Avg Reaksi: ");
                        UART1_SendUint(total_hits ? (total_reaction_us / total_hits / 1000U) : 0U);
                        UART1_SendString(" ms\r\n");
                        UART1_SendString("Tekan SW1-SW4 untuk reset...\r\n");

                        Melody_Lose();
                        Fetch_ButtonEvent(&pressed_id, &pressed_ts);
                        state = STATE_GAME_OVER;
                    }
                }
                break;

            case STATE_INTER_ROUND:
                Fetch_ButtonEvent(&pressed_id, &pressed_ts);
                if ((ms_tick - inter_start_ms) >= INTER_ROUND_MS) {
                    state = STATE_PREPARE_ROUND;
                }
                break;

            case STATE_GAME_OVER:
                if (Fetch_ButtonEvent(&pressed_id, &pressed_ts)) {
                    LED_AllOff();
                    TM1637_DisplayTenths(LEVEL_TIME_MS[0] / 100U);
                    Buzzer_Tone(NOTE_E5, 65U);
                    UART1_SendString("\r\n=== RESET KE IDLE (SIAP LEVEL 1: 14.0 dtk) ===\r\n");
                    delay_ms(200U);
                    Fetch_ButtonEvent(&pressed_id, &pressed_ts);
                    state = STATE_IDLE;
                }
                break;
        }
    }
}
