/* STM32F103C8T6 Bootloader partition: 24 KiB (24 x 1 KiB pages). */
MEMORY {
  FLASH : ORIGIN = 0x08000000, LENGTH = 24576
  RAM   : ORIGIN = 0x20000000, LENGTH = 20480
}
_stack_start = ORIGIN(RAM) + LENGTH(RAM);

ASSERT(__sbss == ADDR(.bss), "startup BSS start mismatch");
ASSERT(__ebss == ADDR(.bss) + SIZEOF(.bss), "startup BSS end escaped section");
ASSERT(__sdata == ADDR(.data), "startup DATA start mismatch");
ASSERT(__edata == ADDR(.data) + SIZEOF(.data), "startup DATA end escaped section");
ASSERT(__sbss >= ORIGIN(RAM) && __ebss <= ORIGIN(RAM) + LENGTH(RAM), "startup BSS outside SRAM");
ASSERT(__sdata >= ORIGIN(RAM) && __edata <= ORIGIN(RAM) + LENGTH(RAM), "startup DATA outside SRAM");
ASSERT(__suninit >= __ebss && __euninit <= ORIGIN(RAM) + LENGTH(RAM), "UNINIT outside SRAM");
ASSERT(__sheap == __euninit && _stack_end == __euninit, "heap/stack boundary mismatch");
ASSERT(_stack_start == ORIGIN(RAM) + LENGTH(RAM), "MSP outside SRAM");
