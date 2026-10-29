/*
 * PC: el mismo banco, para comparar resultados con la placa y depurar.
 */
#define _POSIX_C_SOURCE 199309L
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

#include "platform.h"

void plat_init(void) {}

const char *plat_name(void)
{
    return "PC (host)";
}

uint32_t plat_cycles(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)((uint64_t)ts.tv_sec * 1000000000u + (uint64_t)ts.tv_nsec);
}

float plat_cycles_to_us(uint32_t cycles)
{
    return (float)cycles * 1e-3f;
}

void plat_write(const char *s, size_t n)
{
    fwrite(s, 1, n, stdout);
    fflush(stdout);
}

void plat_led(int on)
{
    (void)on;
}

size_t plat_stack_peak(void)
{
    return 0;
}

size_t plat_heap_free(void)
{
    return 0;
}

void plat_done(int ok)
{
    exit(ok ? 0 : 1);
}
