#include "stm32f4xx.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>

/* =========================================================
 *  TUG OF WAR — STM32F401CCU6 BlackPill (Register / CMSIS)
 *  Tanpa HAL | HSI 16 MHz | Logika 3.3 V
 *
 *  Pin Mapping (sesuai Tabel 3.3 laporan):
 *    PA5  -> SPI1_SCK  (SHCP / Pin 11 74HC595 #1 & #2)
 *    PA7  -> SPI1_MOSI (SER  / Pin 14 74HC595 #1)
 *    PA4  -> GPIO OUT  (STCP / Pin 12 74HC595 #1 & #2)
 *    PA2  -> USART2_TX (RXD CP2102, 115200 8N1)
 *    PB0  -> EXTI0     (Tombol P1, input pull-up, ke GND)
 *    PB1  -> EXTI1     (Tombol P2, input pull-up, ke GND)
 *    PB6  -> TIM4_CH1  (PWM Buzzer via 1k + 2N2222 + 1N4148)
 *    PA1  -> ADC1_IN1  (Wiper Potensiometer 10k)
 * ========================================================= */

typedef enum {
    STATE_READY = 0,
    STATE_COUNTDOWN,
    STATE_PLAYING,
    STATE_WIN
} GameState;

/* Variabel bersama ISR & main loop (wajib volatile) */
static volatile uint32_t tick_ms = 0;
static volatile uint8_t  flag_btn[2] = {0, 0};

/* Status debounce tombol (diakses hanya di main loop) */
static bool     debouncing[2]  = {false, false};
static uint32_t t_debounce[2]  = {0, 0};

/* Status permainan */
static GameState state = STATE_READY;
static int8_t    pos = 0;                  /* -8 .. +8 */
static uint8_t   winner = 0;               /* 1 atau 2 */
static bool      ready_p[2] = {false, false};
static uint32_t  t_state = 0;
static uint32_t  t_recoil = 0;
static uint32_t  t_adc = 0;
static uint32_t  t_blink = 0;
static bool      blink_on = false;
static bool      buzz_active = false;
static uint32_t  t_buzz_off = 0;
static uint32_t  interval_recoil_ms = 625; /* default tengah 250-1000 ms */

/* ================= INISIALISASI PERIFERAL ================= */

static void RCC_Init(void) {
    RCC->CR |= RCC_CR_HSION;
    while ((RCC->CR & RCC_CR_HSIRDY) == 0) {}

    /* Pastikan SYSCLK = HSI (16 MHz), AHB/APB1/APB2 prescaler = 1 */
    RCC->CFGR &= ~(RCC_CFGR_SW | RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2);
    while ((RCC->CFGR & RCC_CFGR_SWS) != 0) {}

    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN | RCC_APB1ENR_TIM4EN | RCC_APB1ENR_USART2EN;
    RCC->APB2ENR |= RCC_APB2ENR_SPI1EN | RCC_APB2ENR_ADC1EN | RCC_APB2ENR_SYSCFGEN;
}

static void GPIO_Init(void) {
    /* PA1: Analog (ADC1_IN1) */
    GPIOA->MODER |=  (3U << (1 * 2));
    GPIOA->PUPDR &= ~(3U << (1 * 2));

    /* PA2: Alternate Function AF7 (USART2_TX) */
    GPIOA->MODER  &= ~(3U << (2 * 2));
    GPIOA->MODER  |=  (2U << (2 * 2));
    GPIOA->AFR[0] &= ~(0xFU << (2 * 4));
    GPIOA->AFR[0] |=  (7U << (2 * 4));

    /* PA4: Output Push-Pull (Latch STCP 74HC595) */
    GPIOA->MODER  &= ~(3U << (4 * 2));
    GPIOA->MODER  |=  (1U << (4 * 2));
    GPIOA->OTYPER &= ~(1U << 4);
    GPIOA->BSRR    =  (1U << 4); /* Latch idle HIGH */

    /* PA5 (SPI1_SCK) & PA7 (SPI1_MOSI): AF5 */
    GPIOA->MODER  &= ~((3U << (5 * 2)) | (3U << (7 * 2)));
    GPIOA->MODER  |=  ((2U << (5 * 2)) | (2U << (7 * 2)));
    GPIOA->AFR[0] &= ~((0xFU << (5 * 4)) | (0xFU << (7 * 4)));
    GPIOA->AFR[0] |=  ((5U << (5 * 4)) | (5U << (7 * 4)));

    /* PB0 (EXTI0) & PB1 (EXTI1): Input Pull-Up */
    GPIOB->MODER &= ~((3U << (0 * 2)) | (3U << (1 * 2)));
    GPIOB->PUPDR &= ~((3U << (0 * 2)) | (3U << (1 * 2)));
    GPIOB->PUPDR |=  ((1U << (0 * 2)) | (1U << (1 * 2)));

    /* PB6: Alternate Function AF2 (TIM4_CH1 PWM Buzzer) */
    GPIOB->MODER  &= ~(3U << (6 * 2));
    GPIOB->MODER  |=  (2U << (6 * 2));
    GPIOB->AFR[0] &= ~(0xFU << (6 * 4));
    GPIOB->AFR[0] |=  (2U << (6 * 4));
}

static void SPI1_Init(void) {
    SPI1->CR1 = 0;
    SPI1->CR2 = 0; /* SSOE = 0 */
    /* MSTR=1, BR=011 (16MHz/16 = 1MHz), CPOL=0, CPHA=0, DFF=0 (8-bit),
       LSBFIRST=0 (MSB first), SSM=1, SSI=1, SPE=1 */
    SPI1->CR1 = SPI_CR1_MSTR |
                (3U << SPI_CR1_BR_Pos) |
                SPI_CR1_SSM |
                SPI_CR1_SSI |
                SPI_CR1_SPE;
}

static void USART2_Init(void) {
    /* 16 MHz / (16 * 115200) = 8.68056 -> mantissa 8, fraction 11 = 0x008B */
    USART2->BRR = 0x008B;
    USART2->CR2 = 0; /* 1 stop bit */
    USART2->CR3 = 0;
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE; /* TX only, tanpa RXNE */
}

static void TIM3_Init(void) {
    /* Tick 1 ms: 16 MHz / (15 + 1) = 1 MHz; 1 MHz / (999 + 1) = 1 kHz */
    TIM3->PSC  = 15;
    TIM3->ARR  = 999;
    TIM3->CNT  = 0;
    TIM3->EGR  = TIM_EGR_UG;
    TIM3->SR   = 0;
    TIM3->DIER = TIM_DIER_UIE;

    NVIC_SetPriority(TIM3_IRQn, 0);
    NVIC_EnableIRQ(TIM3_IRQn);

    TIM3->CR1  = TIM_CR1_CEN;
}

static void TIM4_PWM_Init(void) {
    /* Counter clock 1 MHz: 16 MHz / (15 + 1) */
    TIM4->PSC   = 15;
    TIM4->ARR   = 999; /* default 1 kHz */
    TIM4->CCR1  = 0;   /* mulai diam */
    TIM4->CCMR1 = (6U << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE; /* PWM Mode 1 */
    TIM4->CCER  = TIM_CCER_CC1E; /* aktif HIGH */
    TIM4->EGR   = TIM_EGR_UG;
    TIM4->CR1   = TIM_CR1_ARPE | TIM_CR1_CEN;
}

static void EXTI_Init(void) {
    /* Map EXTI0 -> PB0 (0001), EXTI1 -> PB1 (0001) */
    SYSCFG->EXTICR[0] &= ~0x00FFU;
    SYSCFG->EXTICR[0] |=  0x0011U;

    EXTI->IMR  |= (1U << 0) | (1U << 1);
    EXTI->FTSR |= (1U << 0) | (1U << 1); /* Falling edge (active-LOW) */
    EXTI->RTSR &= ~((1U << 0) | (1U << 1));
    EXTI->PR    = (1U << 0) | (1U << 1); /* Hapus pending awal */

    NVIC_SetPriority(EXTI0_IRQn, 1);
    NVIC_EnableIRQ(EXTI0_IRQn);
    NVIC_SetPriority(EXTI1_IRQn, 1);
    NVIC_EnableIRQ(EXTI1_IRQn);
}

static void ADC1_Init(void) {
    /* PCLK2 / 4 = 4 MHz */
    ADC->CCR  = (1U << ADC_CCR_ADCPRE_Pos);
    ADC1->CR1 = 0;                 /* 12-bit */
    ADC1->SMPR2 = (4U << 3);       /* CH1: 84 siklus */
    ADC1->SQR1 = 0;                /* 1 konversi */
    ADC1->SQR3 = 1U;               /* SQ1 = Channel 1 (PA1) */
    ADC1->CR2 = ADC_CR2_ADON;
}

/* ================= FUNGSI DRIVER ================= */

static void kirim_led(uint16_t pola_on) {
    uint16_t pola_kirim = (uint16_t)(~pola_on); /* Active-LOW: 0 = nyala */

    GPIOA->BSRR = (1U << (4 + 16)); /* PA4 LOW */

    while ((SPI1->SR & SPI_SR_TXE) == 0) {}
    SPI1->DR = (uint8_t)((pola_kirim >> 8) & 0xFF); /* byte tinggi -> IC2 */

    while ((SPI1->SR & SPI_SR_TXE) == 0) {}
    SPI1->DR = (uint8_t)(pola_kirim & 0xFF);        /* byte rendah -> IC1 */

    while ((SPI1->SR & SPI_SR_TXE) == 0) {}
    while ((SPI1->SR & SPI_SR_BSY) != 0) {}

    GPIOA->BSRR = (1U << 4); /* PA4 HIGH (latch) */
}

static uint16_t pos_ke_pola(int8_t p) {
    if (p == 0) return (uint16_t)((1U << 7) | (1U << 8)); /* 2 LED tengah */
    if (p < 0)  return (uint16_t)(1U << (p + 8));         /* -8 -> bit 0 .. -1 -> bit 7 */
    return (uint16_t)(1U << (p + 7));                     /* +1 -> bit 8 .. +8 -> bit 15 */
}

static void kirim_char(char c) {
    while ((USART2->SR & USART_SR_TXE) == 0) {}
    USART2->DR = (uint8_t)c;
}

static void kirim_string(const char *s) {
    while (*s) {
        kirim_char(*s++);
    }
    while ((USART2->SR & USART_SR_TC) == 0) {}
}

static void log_pos(int8_t p) {
    char buf[16];
    int idx = 0;
    buf[idx++] = 'P'; buf[idx++] = 'O'; buf[idx++] = 'S'; buf[idx++] = ',';
    if (p < 0) {
        buf[idx++] = '-';
        buf[idx++] = (char)('0' + (-p));
    } else {
        buf[idx++] = (char)('0' + p);
    }
    buf[idx++] = '\r'; buf[idx++] = '\n'; buf[idx] = '\0';
    kirim_string(buf);
}

static void buzzer_set_freq(int8_t p, uint32_t durasi_ms) {
    uint32_t f_hz = 1000U + (2000U * (uint32_t)abs(p)) / 8U; /* 1..3 kHz */
    uint32_t arr  = (1000000U / f_hz) - 1U;
    TIM4->ARR  = arr;
    TIM4->CCR1 = (arr + 1U) / 2U; /* duty 50% */
    buzz_active = true;
    t_buzz_off  = tick_ms + durasi_ms;
}

static void buzzer_off(void) {
    TIM4->CCR1 = 0;
    buzz_active = false;
}

static uint16_t adc_baca(void) {
    ADC1->CR2 |= ADC_CR2_SWSTART;
    while ((ADC1->SR & ADC_SR_EOC) == 0) {}
    return (uint16_t)(ADC1->DR & 0x0FFFU);
}

/* ================= INTERRUPT SERVICE ROUTINES ================= */

void TIM3_IRQHandler(void) {
    if (TIM3->SR & TIM_SR_UIF) {
        TIM3->SR &= ~TIM_SR_UIF;
        tick_ms++;
    }
}

void EXTI0_IRQHandler(void) {
    if (EXTI->PR & (1U << 0)) {
        flag_btn[0] = 1;
        EXTI->PR = (1U << 0);
    }
}

void EXTI1_IRQHandler(void) {
    if (EXTI->PR & (1U << 1)) {
        flag_btn[1] = 1;
        EXTI->PR = (1U << 1);
    }
}

/* ================= PROGRAM UTAMA ================= */

int main(void) {
    RCC_Init();
    GPIO_Init();
    SPI1_Init();
    USART2_Init();
    TIM3_Init();
    TIM4_PWM_Init();
    EXTI_Init();
    ADC1_Init();

    /* Semua LED mati dulu, lalu tampilkan posisi tengah (READY) */
    kirim_led(0x0000);
    kirim_led(pos_ke_pola(0));
    t_adc = tick_ms;

    while (1) {
        uint32_t now = tick_ms;

        /* Matikan buzzer bila durasi habis */
        if (buzz_active && ((int32_t)(now - t_buzz_off) >= 0)) {
            buzzer_off();
        }

        /* Baca ADC1 tiap 100 ms -> interval recoil 250..1000 ms */
        if ((now - t_adc) >= 100U) {
            t_adc = now;
            uint16_t val = adc_baca();
            interval_recoil_ms = 1000U - ((750U * (uint32_t)val) / 4095U);
        }

        /* Debounce 20 ms untuk kedua tombol (PB0 & PB1) */
        bool valid_press[2] = {false, false};
        for (int i = 0; i < 2; i++) {
            if (flag_btn[i]) {
                flag_btn[i] = 0;
                if (!debouncing[i]) {
                    debouncing[i] = true;
                    t_debounce[i] = now;
                }
            }
            if (debouncing[i] && ((now - t_debounce[i]) >= 20U)) {
                debouncing[i] = false;
                /* Valid jika masih LOW (aktif-LOW) */
                if ((GPIOB->IDR & (1U << i)) == 0) {
                    valid_press[i] = true;
                }
            }
        }

        /* State Machine (READY -> COUNTDOWN -> PLAYING -> WIN) */
        switch (state) {
            case STATE_READY:
                if (valid_press[0]) ready_p[0] = true;
                if (valid_press[1]) ready_p[1] = true;
                if (ready_p[0] && ready_p[1]) {
                    state   = STATE_COUNTDOWN;
                    t_state = now;
                    kirim_led(0xFFFF); /* indikator visual countdown mulai */
                }
                break;

            case STATE_COUNTDOWN:
                /* Tekanan selama countdown diabaikan tanpa penalti */
                if ((now - t_state) >= 3000U) {
                    state    = STATE_PLAYING;
                    pos      = 0;
                    t_recoil = now;
                    kirim_led(pos_ke_pola(pos));
                }
                break;

            case STATE_PLAYING: {
                int8_t delta = 0;
                if (valid_press[0]) delta -= 1; /* P1 tarik ke kiri */
                if (valid_press[1]) delta += 1; /* P2 tarik ke kanan */
                /* Jika P1 & P2 tervalidasi di tick yang sama, delta = 0 */

                bool berubah = false;
                if (delta != 0) {
                    pos += delta;
                    berubah = true;
                    t_recoil = now;
                }

                /* Tarikan balik otomatis menuju tengah (0) */
                if ((now - t_recoil) >= interval_recoil_ms) {
                    t_recoil = now;
                    if (pos > 0) {
                        pos--;
                        berubah = true;
                    } else if (pos < 0) {
                        pos++;
                        berubah = true;
                    }
                }

                if (berubah) {
                    if (pos < -8) pos = -8;
                    if (pos >  8) pos =  8;

                    kirim_led(pos_ke_pola(pos));
                    log_pos(pos);
                    buzzer_set_freq(pos, 35U);

                    if (pos == -8 || pos == 8) {
                        winner   = (pos == -8) ? 1 : 2;
                        state    = STATE_WIN;
                        t_state  = now;
                        t_blink  = now;
                        blink_on = true;
                        buzzer_set_freq(pos, 500U); /* buzzer 500 ms saat WIN */
                        kirim_string((winner == 1) ? "WIN,P1\r\n" : "WIN,P2\r\n");
                    }
                }
                break;
            }

            case STATE_WIN:
                if ((now - t_blink) >= 250U) {
                    t_blink  = now;
                    blink_on = !blink_on;
                    uint16_t win_mask = (winner == 1) ? 0x00FFU : 0xFF00U;
                    kirim_led(blink_on ? win_mask : 0x0000U);
                }
                if ((now - t_state) >= 3000U) {
                    state      = STATE_READY;
                    pos        = 0;
                    winner     = 0;
                    ready_p[0] = false;
                    ready_p[1] = false;
                    buzzer_off();
                    kirim_led(pos_ke_pola(0));
                }
                break;
        }
    }
}