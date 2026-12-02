ENTRY(Reset_Handler)

MEMORY
{
    FLASH (rx) : ORIGIN = 0x08000000, LENGTH = DEFINED(reserve_key2_flash) ? 16K : 512K
    KEY2_CODE (rx) : ORIGIN = 0x08008000, LENGTH = 16K
    SRAM (rwx) : ORIGIN = 0x20000000, LENGTH = 128K
}

_stack_top = ORIGIN(SRAM) + LENGTH(SRAM);

SECTIONS
{
    /* KEY2 uses sectors 0 and 2 for code. Leave sector 3 for the rollover
       marker and sector 7 for the scan journal. */
    .key2_code : { *key2_*.o(.text* .rodata*) *route_planner.o(.text* .rodata*) *qr_alignment.o(.text* .rodata*) } > KEY2_CODE
    .text :
    {
        KEEP(*(.vectors))
        *(.text*)
        *(.rodata*)
        . = ALIGN(4);
    } > FLASH

    .data :
    {
        _data_start = .;
        *(.data*)
        . = ALIGN(4);
        _data_end = .;
    } > SRAM AT > FLASH
    _data_load = LOADADDR(.data);

    .bss (NOLOAD) :
    {
        _bss_start = .;
        *(.bss*) *(COMMON)
        . = ALIGN(4);
        _bss_end = .;
    } > SRAM
}
