ENTRY(Reset_Handler)
MEMORY { FLASH(rx): ORIGIN = 0x08000000, LENGTH = 512K
         RAM(rwx): ORIGIN = 0x20000000, LENGTH = 128K }
_estack = ORIGIN(RAM) + LENGTH(RAM);
SECTIONS {
 .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
 .text : { *(.text*) *(.rodata*) KEEP(*(.init)) KEEP(*(.fini)) . = ALIGN(4); } > FLASH
 .ARM.extab : { *(.ARM.extab*) } > FLASH
 .ARM.exidx : { __exidx_start = .; *(.ARM.exidx*) __exidx_end = .; } > FLASH
 _sidata = LOADADDR(.data);
 .data : { . = ALIGN(4); _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } > RAM AT > FLASH
 .bss : { . = ALIGN(8); _sbss = .; *(.bss*) *(COMMON) . = ALIGN(8); _ebss = .; } > RAM
 .noinit (NOLOAD) : { . = ALIGN(8); _snoinit = .; KEEP(*(.noinit .noinit.*)) . = ALIGN(8); _enoinit = .; } > RAM
 .heap_stack (NOLOAD) : { . = ALIGN(8); end = .; _end = .; . += 0x1000; } > RAM
 ASSERT(_snoinit >= _ebss, "Retained boot storage overlaps BSS clear")
 ASSERT(SIZEOF(.noinit) <= 0x100, "Retained boot storage exceeds reserved budget")
 ASSERT(_enoinit + 0x1000 <= _estack - 0x1000, "RAM including retained boot storage collides with heap/main stack")
}
