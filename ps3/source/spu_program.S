/* The compiled SPU program, embedded in the PPU one. */
	.section .rodata
	.balign 128
	.globl spu_program
spu_program:
	.incbin "spu.elf"
