/* A static program for QEMU's user-mode emulator (qemu-arm): loaded at 64 KiB, Linux's stack. */
ENTRY(_start)
SECTIONS
{
  . = 0x10000;
  .text : { *(.text._start) *(.text .text.*) }
  . = ALIGN(4096);
  .rodata : { *(.rodata .rodata.* .srodata .srodata.*) }
  . = ALIGN(4096);
  .data : { *(.data .data.*) *(.sdata .sdata.*) }
  .bss : { *(.bss .bss.* .sbss .sbss.* COMMON) }
  /DISCARD/ : { *(.eh_frame*) *(.ARM.exidx*) *(.ARM.extab*) }
}
