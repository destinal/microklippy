/* A static program for QEMU's user-mode emulator (qemu-riscv32): loaded at 64 KiB, Linux's stack. */
ENTRY(_start)
SECTIONS
{
  . = 0x10000;
  .text : { *(.text._start) *(.text .text.*) }
  . = ALIGN(4096);
  .rodata : { *(.rodata .rodata.* .srodata .srodata.*) }
  . = ALIGN(4096);
  .data : { *(.data .data.*) PROVIDE(__global_pointer$ = . + 0x800); *(.sdata .sdata.*) }
  .bss : { *(.bss .bss.* .sbss .sbss.* COMMON) }
  /DISCARD/ : { *(.eh_frame*) }
}
