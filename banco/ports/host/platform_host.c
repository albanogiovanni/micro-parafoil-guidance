/*
 * PC: el mismo banco, para comparar resultados con las placas y depurar.
 */
#define _POSIX_C_SOURCE 199309L
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "platform.h"

static char cpu_name[96] = "x86-64";
static uint32_t cpu_mhz;

/* Modelo y frecuencia máxima de la CPU desde /proc y /sys (Linux). */
void plat_init(void)
{
    FILE *fp = fopen("/proc/cpuinfo", "r");
    if (fp) {
        char line[256];
        while (fgets(line, sizeof line, fp)) {
            if (strncmp(line, "model name", 10) == 0) {
                char *v = strchr(line, ':');
                if (v) {
                    snprintf(cpu_name, sizeof cpu_name, "%s", v + 2);
                    cpu_name[strcspn(cpu_name, "\n")] = '\0';
                }
                break;
            }
        }
        fclose(fp);
    }
    fp = fopen("/sys/devices/system/cpu/cpu0/cpufreq/cpuinfo_max_freq", "r");
    if (fp) {
        unsigned long khz;
        if (fscanf(fp, "%lu", &khz) == 1) {
            cpu_mhz = (uint32_t)(khz / 1000u);
        }
        fclose(fp);
    }
}

const char *plat_name(void)
{
    return "PC (host)";
}

const char *plat_cpu(void)
{
    return cpu_name;
}

uint32_t plat_cpu_mhz(void)
{
    return cpu_mhz;
}

uint32_t plat_ram_kb(void)
{
    return 0;
}

uint64_t plat_cycles(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000u + (uint64_t)ts.tv_nsec;
}

float plat_cycles_to_us(uint64_t cycles)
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

int main(void)
{
    return bench_main();
}
