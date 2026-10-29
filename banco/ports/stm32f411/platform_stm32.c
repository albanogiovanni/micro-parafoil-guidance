/*
 * STM32F411 sin HAL: reloj a 100 MHz, UART de salida, contador de ciclos y LED.
 *
 * - Reloj: HSI (16 MHz) -> PLL -> 100 MHz. No depende del cristal, así que
 *   sirve igual en la Black Pill (25 MHz) y en la Nucleo (8 MHz del ST-Link).
 *   APB1 = 50 MHz, APB2 = 100 MHz, flash con 3 estados de espera y caché.
 * - Salida a 115200 8N1 por USART1 (PA9) y USART2 (PA2) a la vez: PA2 es el
 *   puerto virtual del ST-Link en la Nucleo, PA9 el habitual en la Black Pill
 *   con un adaptador USB-serie.
 * - LED: PC13 activo en bajo (Black Pill) o PA5 activo en alto (Nucleo).
 * - Log: todo lo que sale por la UART se graba también en el sector 7 de la
 *   flash, para leerlo después por DFU sin adaptador serie (make read-log).
 *   Se borra en cada arranque.
 */
#include <stdint.h>

#include "platform.h"

#define REG(addr) (*(volatile uint32_t *)(addr))

#define RCC_CR REG(0x40023800u)
#define RCC_PLLCFGR REG(0x40023804u)
#define RCC_CFGR REG(0x40023808u)
#define RCC_AHB1ENR REG(0x40023830u)
#define RCC_APB1ENR REG(0x40023840u)
#define RCC_APB2ENR REG(0x40023844u)
#define FLASH_ACR REG(0x40023C00u)
#define FLASH_KEYR REG(0x40023C04u)
#define FLASH_SR REG(0x40023C0Cu)
#define FLASH_CR REG(0x40023C10u)
#define FLASH_SR_BSY (1u << 16)
#define FLASH_SR_ERRORS 0xF0u /* PGSERR, PGPERR, PGAERR, WRPERR */
#define FLASH_CR_PG (1u << 0)
#define FLASH_CR_SER (1u << 1)
#define FLASH_CR_STRT (1u << 16)
#define FLASH_CR_LOCK (1u << 31)
#define LOG_SECTOR 7u
#define PWR_CR REG(0x40007000u)

#define GPIOA 0x40020000u
#define GPIOC 0x40020800u
#define GPIO_MODER(p) REG((p) + 0x00u)
#define GPIO_OSPEEDR(p) REG((p) + 0x08u)
#define GPIO_BSRR(p) REG((p) + 0x18u)
#define GPIO_AFRL(p) REG((p) + 0x20u)
#define GPIO_AFRH(p) REG((p) + 0x24u)

#define USART1 0x40011000u
#define USART2 0x40004400u
#define USART_SR(u) REG((u) + 0x00u)
#define USART_DR(u) REG((u) + 0x04u)
#define USART_BRR(u) REG((u) + 0x08u)
#define USART_CR1(u) REG((u) + 0x0Cu)
#define USART_SR_TXE (1u << 7)
#define USART_SR_TC (1u << 6)

#define DEMCR REG(0xE000EDFCu)
#define DWT_CTRL REG(0xE0001000u)
#define DWT_CYCCNT REG(0xE0001004u)
#define DWT_LAR REG(0xE0001FB0u)

#define CPU_HZ 100000000u
#define APB1_HZ 50000000u
#define APB2_HZ 100000000u
#define BAUD 115200u

#define STACK_PATTERN 0xA5A5A5A5u
extern uint32_t __stack_limit, _estack;
extern uint8_t __log_start, __log_end;

static volatile uint8_t *log_ptr;
static int log_ok;

static void clock_init(void)
{
    /* Regulador en escala 1 (necesaria por encima de 84 MHz). */
    RCC_APB1ENR |= 1u << 28; /* PWREN */
    (void)RCC_APB1ENR;
    PWR_CR |= 3u << 14;

    RCC_CR |= 1u << 0; /* HSION */
    while (!(RCC_CR & (1u << 1))) {
    }

    /* 3 estados de espera a 100 MHz y 3.3 V; prefetch y cachés de la flash (ART). */
    FLASH_ACR = (1u << 8) | (1u << 9) | (1u << 10) | 3u;
    while ((FLASH_ACR & 0xFu) != 3u) {
    }

    /* AHB /1, APB1 /2, APB2 /1, todavía desde el HSI. */
    RCC_CFGR = 4u << 10;

    /* PLL: 16 MHz / M=16 = 1 MHz, x N=200 = 200 MHz, / P=2 = 100 MHz. */
    const uint32_t mask = 0x3Fu | (0x1FFu << 6) | (3u << 16) | (1u << 22) | (0xFu << 24);
    RCC_PLLCFGR = (RCC_PLLCFGR & ~mask) | 16u | (200u << 6) | (0u << 16) | (0u << 22) | (4u << 24);
    RCC_CR |= 1u << 24; /* PLLON */
    while (!(RCC_CR & (1u << 25))) {
    }

    RCC_CFGR = (RCC_CFGR & ~3u) | 2u; /* SYSCLK = PLL */
    while (((RCC_CFGR >> 2) & 3u) != 2u) {
    }
}

static void uart_init(void)
{
    RCC_AHB1ENR |= (1u << 0) | (1u << 2); /* GPIOA, GPIOC */
    RCC_APB1ENR |= 1u << 17;              /* USART2 */
    RCC_APB2ENR |= 1u << 4;               /* USART1 */
    (void)RCC_APB2ENR;

    /* PA2 = USART2_TX, PA9 = USART1_TX: función alternativa 7. */
    GPIO_MODER(GPIOA) = (GPIO_MODER(GPIOA) & ~((3u << 4) | (3u << 18))) | (2u << 4) | (2u << 18);
    GPIO_OSPEEDR(GPIOA) |= (2u << 4) | (2u << 18);
    GPIO_AFRL(GPIOA) = (GPIO_AFRL(GPIOA) & ~(0xFu << 8)) | (7u << 8);
    GPIO_AFRH(GPIOA) = (GPIO_AFRH(GPIOA) & ~(0xFu << 4)) | (7u << 4);

    USART_BRR(USART2) = (APB1_HZ + BAUD / 2u) / BAUD;
    USART_BRR(USART1) = (APB2_HZ + BAUD / 2u) / BAUD;
    USART_CR1(USART2) = (1u << 13) | (1u << 3); /* UE, TE */
    USART_CR1(USART1) = (1u << 13) | (1u << 3);
}

static void led_init(void)
{
#ifdef BOARD_NUCLEO
    GPIO_MODER(GPIOA) = (GPIO_MODER(GPIOA) & ~(3u << 10)) | (1u << 10);
#else
    GPIO_MODER(GPIOC) = (GPIO_MODER(GPIOC) & ~(3u << 26)) | (1u << 26);
#endif
    plat_led(0);
}

static void dwt_init(void)
{
    DEMCR |= 1u << 24; /* TRCENA */
    DWT_LAR = 0xC5ACCE55u;
    DWT_CYCCNT = 0;
    DWT_CTRL |= 1u; /* CYCCNTENA */
}

static void flash_wait(void)
{
    while (FLASH_SR & FLASH_SR_BSY) {
    }
}

/* Borra el sector del log (1-2 s) y deja la flash lista para programar de a byte. */
static void log_init(void)
{
    log_ptr = &__log_start;
    if (FLASH_CR & FLASH_CR_LOCK) {
        FLASH_KEYR = 0x45670123u;
        FLASH_KEYR = 0xCDEF89ABu;
    }
    flash_wait();
    FLASH_SR = FLASH_SR_ERRORS; /* se limpian escribiendo 1 */
    FLASH_CR = FLASH_CR_SER | (LOG_SECTOR << 3); /* PSIZE = x8 */
    FLASH_CR |= FLASH_CR_STRT;
    flash_wait();
    log_ok = !(FLASH_SR & FLASH_SR_ERRORS);
    FLASH_CR = FLASH_CR_PG; /* programación de a byte */
}

static void log_putc(char c)
{
    if (!log_ok || log_ptr >= &__log_end) {
        return; /* log lleno: se corta, no da la vuelta */
    }
    *log_ptr++ = (uint8_t)c;
    flash_wait();
    if (FLASH_SR & FLASH_SR_ERRORS) {
        log_ok = 0;
    }
}

void plat_init(void)
{
    clock_init();
    uart_init();
    led_init();
    plat_led(1);
    log_init();
    dwt_init();
}

const char *plat_name(void)
{
#ifdef BOARD_NUCLEO
    return "STM32F411 @ 100 MHz (Nucleo-F411RE)";
#else
    return "STM32F411 @ 100 MHz (Black Pill)";
#endif
}

const char *plat_cpu(void)
{
    return "Cortex-M4F";
}

uint32_t plat_cpu_mhz(void)
{
    return CPU_HZ / 1000000u;
}

uint32_t plat_ram_kb(void)
{
    return 128;
}

/* DWT_CYCCNT da la vuelta cada 43 s a 100 MHz: se extiende a 64 bits. */
uint64_t plat_cycles(void)
{
    return plat_extend32(DWT_CYCCNT);
}

float plat_cycles_to_us(uint64_t cycles)
{
    return (float)cycles * (1e6f / (float)CPU_HZ);
}

static void uart_putc(char c)
{
    while (!(USART_SR(USART1) & USART_SR_TXE)) {
    }
    USART_DR(USART1) = (uint8_t)c;
    while (!(USART_SR(USART2) & USART_SR_TXE)) {
    }
    USART_DR(USART2) = (uint8_t)c;
}

void plat_write(const char *s, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        if (s[i] == '\n') {
            uart_putc('\r');
        }
        uart_putc(s[i]);
        log_putc(s[i]);
    }
}

void plat_led(int on)
{
#ifdef BOARD_NUCLEO
    GPIO_BSRR(GPIOA) = on ? (1u << 5) : (1u << 21);
#else
    GPIO_BSRR(GPIOC) = on ? (1u << 29) : (1u << 13); /* activo en bajo */
#endif
}

size_t plat_stack_peak(void)
{
    const uint32_t *p = &__stack_limit;
    while (p < &_estack && *p == STACK_PATTERN) {
        p++;
    }
    return (size_t)((const uint8_t *)&_estack - (const uint8_t *)p);
}

static void delay_ms(uint32_t ms)
{
    uint32_t c0 = DWT_CYCCNT;
    while (DWT_CYCCNT - c0 < ms * (CPU_HZ / 1000u)) {
    }
}

void plat_done(int ok)
{
    while (!(USART_SR(USART1) & USART_SR_TC) || !(USART_SR(USART2) & USART_SR_TC)) {
    }
    uint32_t half = ok ? 500u : 80u;
    for (int on = 1;; on = !on) {
        plat_led(on);
        delay_ms(half);
    }
}

/* Cualquier falla (división, acceso inválido, pila desbordada sobre el heap)
 * termina acá: avisa por la UART y parpadea rápido. */
void HardFault_Handler(void)
{
    static const char msg[] = "\n!!! HARDFAULT\n";
    plat_write(msg, sizeof(msg) - 1);
    plat_done(0);
}

int main(void)
{
    return bench_main();
}
