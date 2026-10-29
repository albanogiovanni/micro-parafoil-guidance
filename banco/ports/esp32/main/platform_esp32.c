/*
 * ESP32 (Xtensa LX6, 240 MHz) con ESP-IDF. El banco corre en la tarea main
 * (núcleo 0); el otro núcleo queda libre.
 *
 * - Salida: consola por UART0 a 115200 (el USB de la DevKit).
 * - Tiempo: CCOUNT, el contador de ciclos del núcleo, extendido a 64 bits.
 * - LED: GPIO2 (el de la mayoría de las DevKit; si la placa no tiene, no pasa nada).
 */
#include <stdio.h>

#include "driver/gpio.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "platform.h"

#define LED_GPIO GPIO_NUM_2

void plat_init(void)
{
    gpio_reset_pin(LED_GPIO);
    gpio_set_direction(LED_GPIO, GPIO_MODE_OUTPUT);
}

const char *plat_name(void)
{
    return "ESP32 DevKit";
}

const char *plat_cpu(void)
{
    return "Xtensa LX6";
}

uint32_t plat_cpu_mhz(void)
{
    return CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;
}

uint32_t plat_ram_kb(void)
{
    return 520;
}

/* CCOUNT da la vuelta cada 18 s a 240 MHz. */
uint64_t plat_cycles(void)
{
    return plat_extend32(esp_cpu_get_cycle_count());
}

float plat_cycles_to_us(uint64_t cycles)
{
    return (float)cycles / (float)CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;
}

void plat_write(const char *s, size_t n)
{
    fwrite(s, 1, n, stdout);
    fflush(stdout);
}

void plat_led(int on)
{
    gpio_set_level(LED_GPIO, on ? 1 : 0);
}

size_t plat_stack_peak(void)
{
    /* En ESP-IDF la marca de agua está en bytes. */
    return CONFIG_ESP_MAIN_TASK_STACK_SIZE - uxTaskGetStackHighWaterMark(NULL);
}

size_t plat_heap_free(void)
{
    return heap_caps_get_free_size(MALLOC_CAP_DEFAULT);
}

void plat_done(int ok)
{
    TickType_t half = pdMS_TO_TICKS(ok ? 500 : 80);
    for (int on = 1;; on = !on) {
        plat_led(on);
        vTaskDelay(half);
    }
}

void app_main(void)
{
    bench_main();
}
