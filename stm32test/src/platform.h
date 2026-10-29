/*
 * Lo poco que el banco necesita de la placa. Hay dos implementaciones:
 * platform_stm32.c (STM32F411, registros directos, sin HAL) y
 * platform_host.c (PC, para comparar y depurar).
 */
#ifndef PLATFORM_H
#define PLATFORM_H

#include <stddef.h>
#include <stdint.h>

void plat_init(void);
const char *plat_name(void);

/* Contador libre de ciclos (DWT->CYCCNT en el STM32, ns en la PC). Da la
 * vuelta: medir siempre restas de uint32_t, de menos de ~40 s. */
uint32_t plat_cycles(void);
float plat_cycles_to_us(uint32_t cycles);

void plat_write(const char *s, size_t n);
void plat_led(int on);

/* Pila máxima usada desde el reset [bytes] (0 si no se sabe). */
size_t plat_stack_peak(void);
/* RAM libre entre el final del heap y el límite de la pila [bytes] (0 si no se sabe). */
size_t plat_heap_free(void);

/* Fin del banco: en la placa deja el LED parpadeando (lento = ok, rápido = falla). */
void plat_done(int ok);

#endif /* PLATFORM_H */
