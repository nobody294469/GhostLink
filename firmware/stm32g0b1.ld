/* STM32G0B1RE: 512 KB flash, 144 KB SRAM */

/* ====================================================================
   stm32g0b1.ld - the LINKER SCRIPT.

   The compiler turns each .c file into pieces of code and data. The linker
   glues the pieces together and needs to be told WHERE in the chip's memory
   each kind of piece goes. This file is that map.

   Two kinds of memory on the STM32G0B1RE:
     FLASH = permanent memory, keeps its content without power. Holds the program.
     RAM   = fast working memory, lost at power-off. Holds variables and the stack.

   Used together with startup.c, which relies on the symbols defined below
   (_estack, _sidata, _sdata, _edata, _sbss, _ebss).
   ==================================================================== */

/* Memory regions. (rx) = read + execute, (rwx) = read + write + execute.
   Addresses are fixed by the chip: flash starts at 0x08000000, RAM at 0x20000000. */
MEMORY
{
  FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 512K
  RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 144K
}
/* _estack = the first address after the end of RAM. The stack (temporary storage for
   function calls) starts here and grows downward. The CPU loads it as the initial stack pointer. */
_estack = ORIGIN(RAM) + LENGTH(RAM);

SECTIONS
{
  /* Vector table first, at the very start of flash, where the CPU looks after reset.
     KEEP = never remove it, even though nothing refers to it by name. */
  .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
  /* Program code (.text) and read-only data such as text strings (.rodata), in flash.
     ALIGN(4) = pad so the next section starts on a 4-byte boundary. */
  .text : { *(.text*) *(.rodata*) . = ALIGN(4); } > FLASH
  /* _sidata = where the start values of .data are STORED (their load address in flash). */
  _sidata = LOADADDR(.data);
  /* .data = variables with a non-zero start value. "> RAM AT > FLASH" means: they live in RAM
     while running, but their start values are saved in flash. startup.c copies them over. */
  .data : { _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } > RAM AT > FLASH
  /* .bss = variables that start at zero. They take RAM only (nothing stored in flash);
     startup.c fills the range _sbss.._ebss with zeros. The big 16 KB file buffer lives here. */
  .bss  : { _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > RAM
}
