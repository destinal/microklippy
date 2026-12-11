/* A static program for QEMU's user-mode emulator (qemu-xtensa): loaded at 64 KiB, Linux's stack.
   The literal pools first: an Xtensa l32r loads from below the instruction. */
ENTRY(_start)
SECTIONS
{
  . = 0x10000;
  .text : { *(.literal .literal.* .text.*.literal) *(.text._start) *(.text .text.*) }
  . = ALIGN(4096);
  .rodata : { *(.rodata .rodata.* .srodata .srodata.*) }
  . = ALIGN(4096);
  .data : { *(.data .data.* .sdata .sdata.*) }
  .bss : { *(.bss .bss.* .sbss .sbss.* COMMON) }
  /DISCARD/ : { *(.eh_frame*) *(.xt.*) *(.xtensa.info) }
}
