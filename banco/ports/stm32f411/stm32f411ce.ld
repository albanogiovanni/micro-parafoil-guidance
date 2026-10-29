/*
 * STM32F411CE / RE: 512 KB de flash, 128 KB de RAM.
 *
 * RAM: .data y .bss abajo, después el heap (crece hacia arriba, lo usa QOCO
 * en pg_guidance_init) y arriba de todo la pila (crece hacia abajo).
 * Con PG_N=21 QOCO pide ~69 KB; _Min_Heap_Size reserva un poco más para que
 * el linker avise si no entra.
 */
ENTRY(Reset_Handler)

_Min_Heap_Size  = 0x13000; /* 76 KB */
_Min_Stack_Size = 0x2000;  /*  8 KB */

/* Flash: sectores 0-6 para el programa; el sector 7 (los últimos 128 KB) guarda
 * el log de la salida, para leerlo por DFU (make read-log). */
MEMORY
{
    FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 384K
    LOG   (r)   : ORIGIN = 0x08060000, LENGTH = 128K
    RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
}

__log_start = ORIGIN(LOG);
__log_end   = ORIGIN(LOG) + LENGTH(LOG);

_estack       = ORIGIN(RAM) + LENGTH(RAM);
__stack_limit = _estack - _Min_Stack_Size;

SECTIONS
{
    .isr_vector :
    {
        . = ALIGN(4);
        KEEP(*(.isr_vector))
        . = ALIGN(4);
    } > FLASH

    .text :
    {
        . = ALIGN(4);
        *(.text*)
        *(.glue_7) *(.glue_7t) *(.eh_frame)
        KEEP(*(.init))
        KEEP(*(.fini))
        . = ALIGN(4);
    } > FLASH

    .rodata :
    {
        . = ALIGN(4);
        *(.rodata*)
        . = ALIGN(4);
    } > FLASH

    .ARM.extab : { *(.ARM.extab* .gnu.linkonce.armextab.*) } > FLASH
    .ARM.exidx :
    {
        __exidx_start = .;
        *(.ARM.exidx* .gnu.linkonce.armexidx.*)
        __exidx_end = .;
    } > FLASH

    .preinit_array :
    {
        PROVIDE_HIDDEN(__preinit_array_start = .);
        KEEP(*(.preinit_array*))
        PROVIDE_HIDDEN(__preinit_array_end = .);
    } > FLASH
    .init_array :
    {
        PROVIDE_HIDDEN(__init_array_start = .);
        KEEP(*(SORT(.init_array.*)))
        KEEP(*(.init_array*))
        PROVIDE_HIDDEN(__init_array_end = .);
    } > FLASH
    .fini_array :
    {
        PROVIDE_HIDDEN(__fini_array_start = .);
        KEEP(*(SORT(.fini_array.*)))
        KEEP(*(.fini_array*))
        PROVIDE_HIDDEN(__fini_array_end = .);
    } > FLASH

    _sidata = LOADADDR(.data);
    .data :
    {
        . = ALIGN(4);
        _sdata = .;
        *(.data*)
        . = ALIGN(4);
        _edata = .;
    } > RAM AT > FLASH

    .bss (NOLOAD) :
    {
        . = ALIGN(4);
        _sbss = .;
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
    } > RAM

    . = ALIGN(8);
    end = .;
    _end = .;

    ASSERT(end + _Min_Heap_Size <= __stack_limit,
           "RAM: no entran .data + .bss + heap de QOCO + pila (probar con un PG_N menor)")
}
