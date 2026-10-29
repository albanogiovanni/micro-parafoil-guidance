/*
 * Lo poco que el banco necesita de cada plataforma. Implementaciones en
 * ports/<plataforma>/: host (PC), stm32f411, esp32 y rp2350.
 *
 * La plataforma define su punto de entrada (main, app_main...) y desde ahí
 * llama a bench_main().
 */
#ifndef PLATFORM_H
#define PLATFORM_H

#include <stddef.h>
#include <stdint.h>

void plat_init(void);
const char *plat_name(void); /* placa */
const char *plat_cpu(void);  /* núcleo, p. ej. "Cortex-M4F" */
uint32_t plat_cpu_mhz(void);
uint32_t plat_ram_kb(void);  /* SRAM total del chip [KB] (0 si no aplica) */

/* Contador libre de 64 bits (ciclos de CPU en las placas, ns en la PC). En
 * las placas se extiende por software un contador de 32 bits: hay que
 * llamarlo al menos una vez por vuelta (17-40 s según el reloj), lo que el
 * banco siempre hace. */
uint64_t plat_cycles(void);
float plat_cycles_to_us(uint64_t cycles);

void plat_write(const char *s, size_t n);
void plat_led(int on);

/* Pila máxima usada desde el reset [bytes] (0 si no se sabe). */
size_t plat_stack_peak(void);
/* Heap libre para malloc [bytes] (0 si no se sabe). */
size_t plat_heap_free(void);

/* Fin del banco: en la placa deja el LED parpadeando (lento = ok, rápido = falla). */
void plat_done(int ok);

int bench_main(void);

/* Extiende un contador de 32 bits a 64. Lo usan los puertos de las placas. */
static inline uint64_t plat_extend32(uint32_t now)
{
    static uint32_t last, high;
    if (now < last) {
        high++;
    }
    last = now;
    return ((uint64_t)high << 32) | now;
}

#endif /* PLATFORM_H */
