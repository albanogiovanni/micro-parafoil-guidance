/*
 * RP2350 (Raspberry Pi Pico 2), núcleo ARM Cortex-M33 a 150 MHz, con pico-sdk.
 *
 * - Salida: USB CDC. El banco espera (con el LED parpadeando) a que la PC
 *   abra el puerto y mande un byte (tools/capture.py --start), para que no se
 *   pierda el comienzo.
 * - Tiempo: DWT_CYCCNT, extendido a 64 bits.
 * - Pila: 16 KB (ver CMakeLists.txt), pintada al arrancar para medir el uso.
 */
#include <malloc.h>
#include <stdio.h>

#include "hardware/clocks.h"
#include "pico/stdlib.h"

#include "platform.h"

#define REG(addr) (*(volatile uint32_t *)(addr))
#define DEMCR REG(0xE000EDFCu)
#define DWT_CTRL REG(0xE0001000u)
#define DWT_CYCCNT REG(0xE0001004u)

#define STACK_PATTERN 0xA5A5A5A5u
extern uint32_t __StackLimit, __StackTop;
extern char __end__, __HeapLimit;

static uint32_t cpu_hz;

/* Pinta la pila desde el límite hasta un poco debajo del puntero actual. */
static void stack_paint(void)
{
    uint32_t *sp;
    __asm volatile("mov %0, sp" : "=r"(sp));
    for (uint32_t *p = &__StackLimit; p < sp - 16; p++) {
        *p = STACK_PATTERN;
    }
}

void plat_init(void)
{
    stack_paint();
    stdio_init_all();
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
    cpu_hz = clock_get_hz(clk_sys);

    DEMCR |= 1u << 24; /* TRCENA */
    DWT_CYCCNT = 0;
    DWT_CTRL |= 1u;    /* CYCCNTENA */

    /* Arranca cuando la PC abre el puerto y además manda un byte
     * (tools/capture.py --start): algunos servicios del sistema abren el
     * puerto un instante al conectar la placa, y con eso solo se perdería el
     * comienzo de la salida. */
    for (int on = 1;; on = !on) {
        if (stdio_usb_connected() && getchar_timeout_us(0) != PICO_ERROR_TIMEOUT) {
            break;
        }
        plat_led(on);
        sleep_ms(100);
    }
    sleep_ms(100);
}

const char *plat_name(void)
{
    return "RP2350 (Pico 2)";
}

const char *plat_cpu(void)
{
    return "Cortex-M33F";
}

uint32_t plat_cpu_mhz(void)
{
    return cpu_hz / 1000000u;
}

uint32_t plat_ram_kb(void)
{
    return 520;
}

/* DWT_CYCCNT da la vuelta cada 28 s a 150 MHz. */
uint64_t plat_cycles(void)
{
    return plat_extend32(DWT_CYCCNT);
}

float plat_cycles_to_us(uint64_t cycles)
{
    return (float)cycles * (1e6f / (float)cpu_hz);
}

void plat_write(const char *s, size_t n)
{
    fwrite(s, 1, n, stdout);
    fflush(stdout);
}

void plat_led(int on)
{
    gpio_put(PICO_DEFAULT_LED_PIN, on);
}

size_t plat_stack_peak(void)
{
    const uint32_t *p = &__StackLimit;
    while (p < &__StackTop && *p == STACK_PATTERN) {
        p++;
    }
    return (size_t)((const uint8_t *)&__StackTop - (const uint8_t *)p);
}

size_t plat_heap_free(void)
{
    struct mallinfo m = mallinfo();
    size_t arena = (size_t)(&__HeapLimit - &__end__);
    return arena - (size_t)m.uordblks;
}

void plat_done(int ok)
{
    stdio_flush();
    uint32_t half = ok ? 500u : 80u;
    for (int on = 1;; on = !on) {
        plat_led(on);
        sleep_ms(half);
    }
}

int main(void)
{
    return bench_main();
}
