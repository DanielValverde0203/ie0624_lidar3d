#include <stdint.h>

/* === REGISTROS RCC Y PWR === */
#define RCC_BASE          0x46020C00UL
#define RCC_AHB2ENR1      (*(volatile uint32_t *)(RCC_BASE + 0x08CUL))
#define RCC_AHB3ENR       (*(volatile uint32_t *)(RCC_BASE + 0x094UL))
#define RCC_APB1ENR1      (*(volatile uint32_t *)(RCC_BASE + 0x09CUL))
#define RCC_APB2ENR       (*(volatile uint32_t *)(RCC_BASE + 0x0A4UL))
#define RCC_APB3ENR       (*(volatile uint32_t *)(RCC_BASE + 0x0A8UL))
#define RCC_CCIPR1        (*(volatile uint32_t *)(RCC_BASE + 0x0E0UL))
#define RCC_CCIPR3        (*(volatile uint32_t *)(RCC_BASE + 0x0E8UL))

#define PWR_BASE          0x46020800UL
#define PWR_SVMCR         (*(volatile uint32_t *)(PWR_BASE + 0x10UL))

/* === GPIOA (Stepper DRV8825: D4=PA12 STEP, D5=PA11 DIR) === */
#define GPIOA_BASE        0x42020000UL
#define GPIOA_MODER       (*(volatile uint32_t *)(GPIOA_BASE + 0x00UL))
#define GPIOA_ODR         (*(volatile uint32_t *)(GPIOA_BASE + 0x14UL))

/* === GPIOB (USART1 LIDAR: D1=PB6 TX, D0=PB7 RX | PWM Motor: D3=PB0) === */
#define GPIOB_BASE        0x42020400UL
#define GPIOB_MODER       (*(volatile uint32_t *)(GPIOB_BASE + 0x00UL))
#define GPIOB_AFRL        (*(volatile uint32_t *)(GPIOB_BASE + 0x20UL))

/* === GPIOG (LPUART1 Consola: PG7 TX, PG8 RX) === */
#define GPIOG_BASE        0x42021800UL
#define GPIOG_MODER       (*(volatile uint32_t *)(GPIOG_BASE + 0x00UL))
#define GPIOG_AFRL        (*(volatile uint32_t *)(GPIOG_BASE + 0x20UL))
#define GPIOG_AFRH        (*(volatile uint32_t *)(GPIOG_BASE + 0x24UL))

/* === TIM3 (PWM 25 kHz en D3=PB0 / TIM3_CH3 / AF2) === */
#define TIM3_BASE         0x40000400UL
#define TIM3_CR1          (*(volatile uint32_t *)(TIM3_BASE + 0x00UL))
#define TIM3_EGR          (*(volatile uint32_t *)(TIM3_BASE + 0x14UL))
#define TIM3_CCMR2        (*(volatile uint32_t *)(TIM3_BASE + 0x1CUL))
#define TIM3_CCER         (*(volatile uint32_t *)(TIM3_BASE + 0x20UL))
#define TIM3_PSC          (*(volatile uint32_t *)(TIM3_BASE + 0x28UL))
#define TIM3_ARR          (*(volatile uint32_t *)(TIM3_BASE + 0x2CUL))
#define TIM3_CCR3         (*(volatile uint32_t *)(TIM3_BASE + 0x3CUL))

/* === USART1 (RPLIDAR A1M8 a 115200 bps @ 4 MHz) === */
#define USART1_BASE       0x40013800UL
#define USART1_CR1        (*(volatile uint32_t *)(USART1_BASE + 0x00UL))
#define USART1_CR3        (*(volatile uint32_t *)(USART1_BASE + 0x08UL))
#define USART1_BRR        (*(volatile uint32_t *)(USART1_BASE + 0x0CUL))
#define USART1_ISR        (*(volatile uint32_t *)(USART1_BASE + 0x1CUL))
#define USART1_ICR        (*(volatile uint32_t *)(USART1_BASE + 0x20UL))
#define USART1_RDR        (*(volatile uint32_t *)(USART1_BASE + 0x24UL))
#define USART1_TDR        (*(volatile uint32_t *)(USART1_BASE + 0x28UL))

/* === LPUART1 (Consola /dev/ttyHS1 a 115200 bps) === */
#define LPUART1_BASE      0x46002400UL
#define LPUART1_CR1       (*(volatile uint32_t *)(LPUART1_BASE + 0x00UL))
#define LPUART1_BRR       (*(volatile uint32_t *)(LPUART1_BASE + 0x0CUL))
#define LPUART1_ISR       (*(volatile uint32_t *)(LPUART1_BASE + 0x1CUL))
#define LPUART1_TDR       (*(volatile uint32_t *)(LPUART1_BASE + 0x28UL))

/* === SYSTICK (4 MHz) === */
#define SYST_CSR          (*(volatile uint32_t *)0xE000E010UL)
#define SYST_RVR          (*(volatile uint32_t *)0xE000E014UL)
#define SYST_CVR          (*(volatile uint32_t *)0xE000E018UL)

#define POINTS_PER_ANGLE  600U

void Reset_Handler(void);
void Default_Handler(void) { while (1); }

extern uint32_t _estack;
__attribute__((section(".isr_vector")))
const void *vector_table[16] = {
    &_estack, Reset_Handler, Default_Handler, Default_Handler,
    Default_Handler, Default_Handler, Default_Handler, 0,
    0, 0, 0, Default_Handler,
    Default_Handler, 0, Default_Handler, Default_Handler
};

static void delay_ms(uint32_t ms) {
    SYST_RVR = 4000UL - 1UL;
    SYST_CVR = 0;
    SYST_CSR = 5UL;
    for (uint32_t i = 0; i < ms; i++) {
        while (!(SYST_CSR & (1UL << 16)));
    }
    SYST_CSR = 0;
}

static void lpuart1_init(void) {
    RCC_AHB3ENR  |= (1UL << 2);
    PWR_SVMCR    |= (1UL << 29);
    RCC_AHB2ENR1 |= (1UL << 6);
    RCC_APB3ENR  |= (1UL << 6);
    RCC_CCIPR3   &= ~(3UL << 0);

    GPIOG_MODER &= ~((3UL << (7 * 2)) | (3UL << (8 * 2)));
    GPIOG_MODER |=  ((2UL << (7 * 2)) | (2UL << (8 * 2)));
    GPIOG_AFRL  &= ~(0xFUL << (7 * 4));
    GPIOG_AFRL  |=  (0x8UL << (7 * 4));
    GPIOG_AFRH  &= ~(0xFUL << (0 * 4));
    GPIOG_AFRH  |=  (0x8UL << (0 * 4));

    LPUART1_CR1 = 0;
    LPUART1_BRR = 8889UL;
    LPUART1_CR1 = (1UL << 3) | (1UL << 2) | (1UL << 0);
}

static void lpuart1_putc(char c) {
    while (!(LPUART1_ISR & (1UL << 7)));
    LPUART1_TDR = (uint8_t)c;
}

static void lpuart1_puts(const char *s) {
    while (*s) { lpuart1_putc(*s++); }
}

static void lpuart1_putu32(uint32_t v) {
    char buf[12];
    int i = 0;
    if (v == 0) { lpuart1_putc('0'); return; }
    while (v > 0) { buf[i++] = (char)('0' + (v % 10)); v /= 10; }
    while (i > 0) { lpuart1_putc(buf[--i]); }
}

static void stepper_init(void) {
    RCC_AHB2ENR1 |= (1UL << 0);
    GPIOA_MODER &= ~((3UL << (11 * 2)) | (3UL << (12 * 2)));
    GPIOA_MODER |=  ((1UL << (11 * 2)) | (1UL << (12 * 2)));
    GPIOA_ODR   &= ~((1UL << 11) | (1UL << 12));
}

static void stepper_move(uint32_t steps, uint8_t dir) {
    if (dir) { GPIOA_ODR |=  (1UL << 11); }
    else     { GPIOA_ODR &= ~(1UL << 11); }
    delay_ms(5);

    for (uint32_t i = 0; i < steps; i++) {
        GPIOA_ODR |=  (1UL << 12);
        delay_ms(10);
        GPIOA_ODR &= ~(1UL << 12);
        delay_ms(10);
    }
}

static void lidar_motor_pwm_init(uint16_t duty_ticks) {
    RCC_AHB2ENR1 |= (1UL << 1);
    RCC_APB1ENR1 |= (1UL << 1);

    GPIOB_MODER &= ~(3UL << (0 * 2));
    GPIOB_MODER |=  (2UL << (0 * 2));
    GPIOB_AFRL  &= ~(0xFUL << (0 * 4));
    GPIOB_AFRL  |=  (0x2UL << (0 * 4));

    TIM3_CR1   = 0;
    TIM3_PSC   = 0;
    TIM3_ARR   = 159;
    TIM3_CCR3  = duty_ticks;
    TIM3_CCMR2 = (6UL << 4) | (1UL << 3);
    TIM3_CCER  = (1UL << 8);
    TIM3_EGR   = (1UL << 0);
    TIM3_CR1   = (1UL << 7) | (1UL << 0);
}

static void usart1_init(void) {
    RCC_AHB2ENR1 |= (1UL << 1);
    RCC_APB2ENR  |= (1UL << 14);
    RCC_CCIPR1   &= ~(3UL << 0);

    GPIOB_MODER &= ~((3UL << (6 * 2)) | (3UL << (7 * 2)));
    GPIOB_MODER |=  ((2UL << (6 * 2)) | (2UL << (7 * 2)));
    GPIOB_AFRL  &= ~((0xFUL << (6 * 4)) | (0xFUL << (7 * 4)));
    GPIOB_AFRL  |=  ((0x7UL << (6 * 4)) | (0x7UL << (7 * 4)));

    USART1_CR1 = 0;
    USART1_CR3 = (1UL << 12);
    USART1_BRR = 35UL;
    USART1_ICR = 0xFFFFFFFFUL;
    USART1_CR1 = (1UL << 3) | (1UL << 2) | (1UL << 0);
}

static void usart1_putc(uint8_t b) {
    while (!(USART1_ISR & (1UL << 7)));
    USART1_TDR = b;
}

static int usart1_getc_timeout(void) {
    for (uint32_t t = 0; t < 250000UL; t++) {
        if (USART1_ISR & (1UL << 5)) {
            return (int)(USART1_RDR & 0xFF);
        }
    }
    return -1;
}

static void usart1_flush(void) {
    USART1_ICR = 0xFFFFFFFFUL;
    while (USART1_ISR & (1UL << 5)) {
        (void)USART1_RDR;
    }
}

static void lidar_stop(void) {
    usart1_putc(0xA5);
    usart1_putc(0x25);
    delay_ms(20);
    usart1_flush();
}

static void lidar_read_points(uint32_t elev_deg, uint32_t num_points) {
    usart1_flush();

    uint32_t captured = 0;
    uint32_t timeouts = 0;

    while (captured < num_points) {
        int r0 = usart1_getc_timeout();
        if (r0 < 0) {
            if (++timeouts > 3) {
                lpuart1_puts("# TIMEOUT leyendo puntos del LIDAR\r\n");
                break;
            }
            continue;
        }
        uint8_t b0 = (uint8_t)r0;
        if (((b0 & 0x01) ^ ((b0 >> 1) & 0x01)) == 0) continue;

        int r1 = usart1_getc_timeout();
        if (r1 < 0) continue;
        uint8_t b1 = (uint8_t)r1;
        if ((b1 & 0x01) == 0) continue;

        int r2 = usart1_getc_timeout();
        int r3 = usart1_getc_timeout();
        int r4 = usart1_getc_timeout();
        if (r2 < 0 || r3 < 0 || r4 < 0) continue;

        uint32_t quality   = (uint32_t)(b0 >> 2);
        uint32_t angle_raw = ((uint32_t)r2 << 7) | (uint32_t)(b1 >> 1);
        uint32_t dist_mm   = (((uint32_t)r4 << 8) | (uint32_t)r3) >> 2;
        uint32_t ang_int   = angle_raw >> 6;

        if (ang_int < 360U && dist_mm > 100U && dist_mm < 12000U && quality > 0U) {
            uint32_t ang_dec = ((angle_raw & 0x3F) * 10U) >> 6;

            lpuart1_puts("P,");
            lpuart1_putu32(elev_deg);
            lpuart1_putc(',');
            lpuart1_putu32(ang_int);
            lpuart1_putc('.');
            lpuart1_putu32(ang_dec);
            lpuart1_putc(',');
            lpuart1_putu32(dist_mm);
            lpuart1_puts("\r\n");

            captured++;
            usart1_flush();
        }
    }
}

int main(void) {
    const uint32_t angles[5]     = {0, 22, 45, 67, 90};
    const uint32_t step_inc[5]   = {0, 12, 13, 12, 13}; /* Total: 50 pasos = 90 deg */

    lpuart1_init();
    stepper_init();
    usart1_init();
    lidar_motor_pwm_init(120);

    lpuart1_puts("\r\nSTART_SCAN\r\n");
    for (int s = 4; s > 0; s--) {
        lpuart1_puts("# Iniciando en ");
        lpuart1_putu32((uint32_t)s);
        lpuart1_puts("...\r\n");
        delay_ms(1000);
    }

    /* Arrancar SCAN una sola vez para todo el barrido */
    lidar_stop();
    usart1_putc(0xA5);
    usart1_putc(0x20);
    for (int i = 0; i < 7; i++) {
        if (usart1_getc_timeout() < 0) {
            lpuart1_puts("# TIMEOUT esperando descriptor SCAN inicial\r\n");
            break;
        }
    }

    for (int i = 0; i < 5; i++) {
        if (step_inc[i] > 0) {
            lpuart1_puts("# [STEPPER] Moviendo a ");
            lpuart1_putu32(angles[i]);
            lpuart1_puts(" deg...\r\n");
            stepper_move(step_inc[i], 1);
            delay_ms(1200);
        }

        lpuart1_puts("# [LIDAR] Capturando nivel ");
        lpuart1_putu32(angles[i]);
        lpuart1_puts(" deg\r\n");
        lidar_read_points(angles[i], POINTS_PER_ANGLE);
    }

    /* Regresar 50 pasos (90 deg) a 0 deg */
    lidar_stop();
    lpuart1_puts("# [STEPPER] Regresando a 0 deg...\r\n");
    stepper_move(50U, 0);
    TIM3_CCR3 = 0;

    lpuart1_puts("END_SCAN\r\n");

    while (1) {
        delay_ms(3000);
        lpuart1_puts("# Escaneo terminado (esperando reset)\r\n");
    }
    return 0;
}

void Reset_Handler(void) {
    extern uint32_t _etext, _sdata, _edata, _sbss, _ebss;
    uint32_t *src = &_etext, *dst = &_sdata;
    while (dst < &_edata) { *dst++ = *src++; }
    dst = &_sbss;
    while (dst < &_ebss) { *dst++ = 0; }
    main();
    while (1);
}
