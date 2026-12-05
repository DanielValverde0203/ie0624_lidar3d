#include <stdint.h>

#define RCC_BASE          0x46020C00UL
#define RCC_AHB2ENR1      (*(volatile uint32_t *)(RCC_BASE + 0x08CUL))
#define RCC_AHB3ENR       (*(volatile uint32_t *)(RCC_BASE + 0x094UL))
#define RCC_APB1LENR      (*(volatile uint32_t *)(RCC_BASE + 0x09CUL))
#define RCC_APB2ENR       (*(volatile uint32_t *)(RCC_BASE + 0x0A4UL))
#define RCC_APB3ENR       (*(volatile uint32_t *)(RCC_BASE + 0x0A8UL))
#define RCC_CCIPR1        (*(volatile uint32_t *)(RCC_BASE + 0x0E0UL))
#define RCC_CCIPR3        (*(volatile uint32_t *)(RCC_BASE + 0x0E8UL))

#define PWR_BASE          0x46020800UL
#define PWR_SVMCR         (*(volatile uint32_t *)(PWR_BASE + 0x10UL))

#define GPIOB_BASE        0x42020400UL
#define GPIOB_MODER       (*(volatile uint32_t *)(GPIOB_BASE + 0x00UL))
#define GPIOB_PUPDR       (*(volatile uint32_t *)(GPIOB_BASE + 0x0CUL))
#define GPIOB_IDR         (*(volatile uint32_t *)(GPIOB_BASE + 0x10UL))
#define GPIOB_AFRL        (*(volatile uint32_t *)(GPIOB_BASE + 0x20UL))

#define GPIOG_BASE        0x42021800UL
#define GPIOG_MODER       (*(volatile uint32_t *)(GPIOG_BASE + 0x00UL))
#define GPIOG_AFRL        (*(volatile uint32_t *)(GPIOG_BASE + 0x20UL))
#define GPIOG_AFRH        (*(volatile uint32_t *)(GPIOG_BASE + 0x24UL))

#define GPIOH_BASE        0x42021C00UL
#define GPIOH_MODER       (*(volatile uint32_t *)(GPIOH_BASE + 0x00UL))
#define GPIOH_ODR         (*(volatile uint32_t *)(GPIOH_BASE + 0x14UL))

#define TIM3_BASE         0x40000400UL
#define TIM3_CR1          (*(volatile uint32_t *)(TIM3_BASE + 0x00UL))
#define TIM3_EGR          (*(volatile uint32_t *)(TIM3_BASE + 0x14UL))
#define TIM3_CCMR2        (*(volatile uint32_t *)(TIM3_BASE + 0x1CUL))
#define TIM3_CCER         (*(volatile uint32_t *)(TIM3_BASE + 0x20UL))
#define TIM3_PSC          (*(volatile uint32_t *)(TIM3_BASE + 0x28UL))
#define TIM3_ARR          (*(volatile uint32_t *)(TIM3_BASE + 0x2CUL))
#define TIM3_CCR3         (*(volatile uint32_t *)(TIM3_BASE + 0x3CUL))

#define USART1_BASE       0x40013800UL
#define USART1_CR1        (*(volatile uint32_t *)(USART1_BASE + 0x00UL))
#define USART1_CR2        (*(volatile uint32_t *)(USART1_BASE + 0x04UL))
#define USART1_BRR        (*(volatile uint32_t *)(USART1_BASE + 0x0CUL))
#define USART1_ISR        (*(volatile uint32_t *)(USART1_BASE + 0x1CUL))
#define USART1_ICR        (*(volatile uint32_t *)(USART1_BASE + 0x20UL))
#define USART1_RDR        (*(volatile uint32_t *)(USART1_BASE + 0x24UL))
#define USART1_TDR        (*(volatile uint32_t *)(USART1_BASE + 0x28UL))

#define LPUART1_BASE      0x46002400UL
#define LPUART1_CR1       (*(volatile uint32_t *)(LPUART1_BASE + 0x00UL))
#define LPUART1_BRR       (*(volatile uint32_t *)(LPUART1_BASE + 0x0CUL))
#define LPUART1_ISR       (*(volatile uint32_t *)(LPUART1_BASE + 0x1CUL))
#define LPUART1_TDR       (*(volatile uint32_t *)(LPUART1_BASE + 0x28UL))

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

static void delay_cycles(volatile uint32_t c) {
    while (c--) { __asm__("nop"); }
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

static void lpuart1_puthex(uint8_t b) {
    const char hex[] = "0123456789ABCDEF";
    lpuart1_putc(hex[b >> 4]);
    lpuart1_putc(hex[b & 0x0F]);
}

static void rplidar_motor_on(void) {
    RCC_AHB2ENR1 |= (1UL << 1);
    RCC_APB1LENR |= (1UL << 1);

    GPIOB_MODER &= ~(3UL << (0 * 2));
    GPIOB_MODER |=  (2UL << (0 * 2));
    GPIOB_AFRL  &= ~(0xFUL << (0 * 4));
    GPIOB_AFRL  |=  (0x2UL << (0 * 4));

    TIM3_CR1   = 0;
    TIM3_PSC   = 0UL;
    TIM3_ARR   = 159UL;
    TIM3_CCR3  = 96UL;
    TIM3_CCMR2 &= ~(0xFFUL << 0);
    TIM3_CCMR2 |=  (6UL << 4) | (1UL << 3);
    TIM3_CCER  |= (1UL << 8);
    TIM3_EGR    = (1UL << 0);
    TIM3_CR1   |= (1UL << 7) | (1UL << 0);
}

static void usart1_init(uint8_t swap_pins) {
    RCC_AHB2ENR1 |= (1UL << 1);
    RCC_APB2ENR  |= (1UL << 14);
    RCC_CCIPR1   &= ~(3UL << 0);

    GPIOB_MODER &= ~((3UL << (6 * 2)) | (3UL << (7 * 2)));
    GPIOB_MODER |=  ((2UL << (6 * 2)) | (2UL << (7 * 2)));
    GPIOB_AFRL  &= ~((0xFUL << (6 * 4)) | (0xFUL << (7 * 4)));
    GPIOB_AFRL  |=  ((0x7UL << (6 * 4)) | (0x7UL << (7 * 4)));
    /* Pull-up en AMBOS pines PB6 y PB7 */
    GPIOB_PUPDR &= ~((3UL << (6 * 2)) | (3UL << (7 * 2)));
    GPIOB_PUPDR |=  ((1UL << (6 * 2)) | (1UL << (7 * 2)));

    USART1_CR1 = 0;
    USART1_CR2 = swap_pins ? (1UL << 15) : 0UL; /* Bit 15: TXRXSWAP */
    USART1_BRR = 35UL; /* 115200 bps @ 4 MHz */
    USART1_CR1 = (1UL << 3) | (1UL << 2) | (1UL << 0);

    delay_cycles(10000);
    while (USART1_ISR & (1UL << 5)) { (void)USART1_RDR; }
    USART1_ICR = 0xFFFFFFFFUL;
}

static void lidar_send_cmd(uint8_t b1, uint8_t b2) {
    while (!(USART1_ISR & (1UL << 7)));
    USART1_TDR = b1;
    while (!(USART1_ISR & (1UL << 7)));
    USART1_TDR = b2;
    while (!(USART1_ISR & (1UL << 6)));
}

static void listen_window(uint32_t loops) {
    uint32_t got_bytes = 0;
    for (uint32_t i = 0; i < loops; i++) {
        if (USART1_ISR & 0x0FUL) {
            USART1_ICR = 0x0FUL;
        }
        if (USART1_ISR & (1UL << 5)) {
            uint8_t b = (uint8_t)(USART1_RDR & 0xFF);
            got_bytes++;
            lpuart1_puthex(b);
            if (b >= 32 && b <= 126) {
                lpuart1_putc('(');
                lpuart1_putc((char)b);
                lpuart1_putc(')');
            }
            lpuart1_putc(' ');
            i = 0; /* Extender ventana mientras sigan llegando bytes */
        }
    }
    if (got_bytes == 0) {
        lpuart1_puts("SIN RESPUESTA");
    }
    lpuart1_puts("\r\n");
}

int main(void) {
    RCC_AHB2ENR1 |= (1UL << 7);
    GPIOH_MODER &= ~(3UL << (11 * 2));
    GPIOH_MODER |=  (1UL << (11 * 2));

    lpuart1_init();
    rplidar_motor_on();

    lpuart1_puts("\r\n=== TEST DE COMANDOS DE DIAGNOSTICO RPLIDAR A1M8 ===\r\n");

    uint8_t swap = 0;

    while (1) {
        GPIOH_ODR ^= (1UL << 11);

        uint8_t pb7 = (GPIOB_IDR >> 7) & 1;
        uint8_t pb6 = (GPIOB_IDR >> 6) & 1;

        lpuart1_puts("--------------------------------------------------\r\n");
        if (swap == 0) {
            lpuart1_puts("[MODO NORMAL: D1(PB6)=TX -> LIDAR_RX | D0(PB7)=RX <- LIDAR_TX]\r\n");
        } else {
            lpuart1_puts("[MODO SWAP  : D0(PB7)=TX -> LIDAR_RX | D1(PB6)=RX <- LIDAR_TX]\r\n");
        }
        lpuart1_puts("Nivel electrico pines: D0(PB7)=");
        lpuart1_putc('0' + pb7);
        lpuart1_puts(" | D1(PB6)=");
        lpuart1_putc('0' + pb6);
        lpuart1_puts("\r\n");

        /* 1. Enviar GET_HEALTH (A5 52) -> Debe devolver A5 5A 03 00 00 00 06 ... */
        lpuart1_puts("  1) Enviando GET_HEALTH (A5 52) -> RX: ");
        lidar_send_cmd(0xA5, 0x52);
        lpuart1_puts("[ISR="); lpuart1_puthex((uint8_t)(USART1_ISR & 0xFF)); lpuart1_puts("] "); listen_window(250000UL);

        /* 2. Enviar GET_INFO (A5 50) -> Debe devolver A5 5A 14 00 00 00 04 ... */
        lpuart1_puts("  2) Enviando GET_INFO   (A5 50) -> RX: ");
        lidar_send_cmd(0xA5, 0x50);
        lpuart1_puts("[ISR="); lpuart1_puthex((uint8_t)(USART1_ISR & 0xFF)); lpuart1_puts("] "); listen_window(250000UL);

        /* 3. Enviar RESET (A5 40) -> Debe devolver banner ASCII "RP LIDAR System..." */
        lpuart1_puts("  3) Enviando RESET      (A5 40) -> RX: ");
        /* reset desactivado */
        listen_window(450000UL);

        /* swap desactivado */ /* Probar orientacion opuesta en el siguiente ciclo */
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
