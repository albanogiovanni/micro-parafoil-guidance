/*
 * Cada prueba repite su núcleo duplicando las vueltas hasta que tarda al menos
 * BENCH_MIN_US, y reporta la tasa de esa última medición. Los núcleos usan
 * varios acumuladores independientes (mide rendimiento, no latencia) y
 * terminan en una variable volatile para que el compilador no los elimine.
 * En la PC el compilador puede vectorizar (SIMD): es lo que rinde de verdad.
 */
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "cpu_bench.h"
#include "out.h"
#include "platform.h"

#define BENCH_MIN_US 200000.0f
#define MEMCPY_BYTES 4096
#define GATHER_LEN 1024

static volatile float sink_f;
static volatile double sink_d;
static volatile uint32_t sink_u;
static volatile float seed_f = 0.999999f;
static volatile double seed_d = 0.999999;
static volatile uint32_t seed_u = 1664525u;

static uint8_t *mem_a, *mem_b;
static float *gather_data;
static uint16_t *gather_idx;

/* Cada función hace n vueltas y devuelve cuántas operaciones hizo. */
typedef float (*kernel)(uint32_t n);

static float k_fma_f32(uint32_t n)
{
    const float m = seed_f, c = 1e-6f;
    float a0 = 1, a1 = 2, a2 = 3, a3 = 4, a4 = 5, a5 = 6, a6 = 7, a7 = 8;
    for (uint32_t i = 0; i < n; i++) {
        a0 = a0 * m + c; a1 = a1 * m + c; a2 = a2 * m + c; a3 = a3 * m + c;
        a4 = a4 * m + c; a5 = a5 * m + c; a6 = a6 * m + c; a7 = a7 * m + c;
    }
    sink_f = a0 + a1 + a2 + a3 + a4 + a5 + a6 + a7;
    return 16.0f * (float)n; /* 8 multiplicaciones + 8 sumas */
}

static float k_fma_f64(uint32_t n)
{
    const double m = seed_d, c = 1e-6;
    double a0 = 1, a1 = 2, a2 = 3, a3 = 4, a4 = 5, a5 = 6, a6 = 7, a7 = 8;
    for (uint32_t i = 0; i < n; i++) {
        a0 = a0 * m + c; a1 = a1 * m + c; a2 = a2 * m + c; a3 = a3 * m + c;
        a4 = a4 * m + c; a5 = a5 * m + c; a6 = a6 * m + c; a7 = a7 * m + c;
    }
    sink_d = a0 + a1 + a2 + a3 + a4 + a5 + a6 + a7;
    return 16.0f * (float)n;
}

static float k_div_f32(uint32_t n)
{
    /* x = d / x oscila entre x0 y d/x0: no se va a 0 ni a infinito. */
    const float d = 2.0f * seed_f;
    float x0 = 1.1f, x1 = 1.2f, x2 = 1.3f, x3 = 1.4f;
    for (uint32_t i = 0; i < n; i++) {
        x0 = d / x0; x1 = d / x1; x2 = d / x2; x3 = d / x3;
    }
    sink_f = x0 + x1 + x2 + x3;
    return 4.0f * (float)n;
}

static float k_sqrt_f32(uint32_t n)
{
    /* x = sqrt(x + c) converge a un punto fijo, siempre positivo. */
    const float c = seed_f;
    float x0 = 1.0f, x1 = 2.0f, x2 = 3.0f, x3 = 4.0f;
    for (uint32_t i = 0; i < n; i++) {
        x0 = sqrtf(x0 + c); x1 = sqrtf(x1 + c); x2 = sqrtf(x2 + c); x3 = sqrtf(x3 + c);
    }
    sink_f = x0 + x1 + x2 + x3;
    return 4.0f * (float)n;
}

static float k_mac_i32(uint32_t n)
{
    const uint32_t m = seed_u, c = 1013904223u;
    uint32_t a0 = 1, a1 = 2, a2 = 3, a3 = 4, a4 = 5, a5 = 6, a6 = 7, a7 = 8;
    for (uint32_t i = 0; i < n; i++) {
        a0 = a0 * m + c; a1 = a1 * m + c; a2 = a2 * m + c; a3 = a3 * m + c;
        a4 = a4 * m + c; a5 = a5 * m + c; a6 = a6 * m + c; a7 = a7 * m + c;
    }
    sink_u = a0 ^ a1 ^ a2 ^ a3 ^ a4 ^ a5 ^ a6 ^ a7;
    return 16.0f * (float)n;
}

static float k_memcpy(uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        memcpy((i & 1u) ? mem_a : mem_b, (i & 1u) ? mem_b : mem_a, MEMCPY_BYTES);
    }
    sink_u = mem_a[seed_u & (MEMCPY_BYTES - 1)];
    return (float)n * (float)MEMCPY_BYTES;
}

/* Suma con índices desordenados: el patrón de los productos de matrices ralas. */
static float k_gather(uint32_t n)
{
    float s0 = 0, s1 = 0, s2 = 0, s3 = 0;
    for (uint32_t i = 0; i < n; i++) {
        for (int j = 0; j < GATHER_LEN; j += 4) {
            s0 += gather_data[gather_idx[j]];
            s1 += gather_data[gather_idx[j + 1]];
            s2 += gather_data[gather_idx[j + 2]];
            s3 += gather_data[gather_idx[j + 3]];
        }
    }
    sink_f = s0 + s1 + s2 + s3;
    return (float)n * (float)GATHER_LEN;
}

/* Devuelve operaciones por microsegundo. */
static float measure(kernel k)
{
    uint32_t n = 16;
    for (;;) {
        uint64_t c0 = plat_cycles();
        float ops = k(n);
        float us = plat_cycles_to_us(plat_cycles() - c0);
        if (us >= BENCH_MIN_US || n >= (1u << 30)) {
            return ops / us;
        }
        n *= 2;
    }
}

bool cpu_bench_run(void)
{
    mem_a = malloc(MEMCPY_BYTES);
    mem_b = malloc(MEMCPY_BYTES);
    gather_data = malloc(GATHER_LEN * sizeof(float));
    gather_idx = malloc(GATHER_LEN * sizeof(uint16_t));
    bool ok = mem_a && mem_b && gather_data && gather_idx;
    if (ok) {
        memset(mem_a, 0x5A, MEMCPY_BYTES);
        memset(mem_b, 0xA5, MEMCPY_BYTES);
        uint32_t r = 12345u;
        for (int i = 0; i < GATHER_LEN; i++) {
            gather_data[i] = (float)i * 0.001f;
            gather_idx[i] = (uint16_t)i;
        }
        for (int i = GATHER_LEN - 1; i > 0; i--) { /* permutación aleatoria (Fisher-Yates) */
            r = r * 1664525u + 1013904223u;
            int j = (int)((r >> 8) % (uint32_t)(i + 1));
            uint16_t t = gather_idx[i];
            gather_idx[i] = gather_idx[j];
            gather_idx[j] = t;
        }

        out("CPU,float_mul_suma,%.1f,MFLOPS\n", (double)measure(k_fma_f32));
        out("CPU,double_mul_suma,%.1f,MFLOPS\n", (double)measure(k_fma_f64));
        out("CPU,float_div,%.2f,ns/op\n", (double)(1e3f / measure(k_div_f32)));
        out("CPU,float_sqrt,%.2f,ns/op\n", (double)(1e3f / measure(k_sqrt_f32)));
        out("CPU,int32_mul_suma,%.1f,MOPS\n", (double)measure(k_mac_i32));
        out("CPU,memcpy,%.1f,MB/s\n", (double)measure(k_memcpy));
        out("CPU,lectura_dispersa,%.2f,ns/elem\n", (double)(1e3f / measure(k_gather)));
    }
    free(mem_a);
    free(mem_b);
    free(gather_data);
    free(gather_idx);
    return ok;
}
