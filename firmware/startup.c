/* Cortex-M0+ startup for STM32G0B1: vector table, .data copy, .bss clear, then main(). */

/* ====================================================================
   startup.c - the very first code that runs after power-on or reset.

   WHAT THIS FILE DOES
   - Holds the VECTOR TABLE: a list of addresses at the start of flash.
     On reset the CPU reads entry 0 (the initial stack pointer) and entry 1
     (the address of Reset_Handler) and jumps there. For every interrupt the
     CPU looks up its handler address in this table.
   - Reset_Handler prepares RAM before main() may run (the C language
     expects this):
       .data = global variables with a non-zero start value. Their start
               values are stored in flash, so we copy them to RAM.
       .bss  = global variables that start at zero. We fill that RAM with 0.
     (In this project .data is empty, so the size report shows data 0.)
   - Handlers we do not write ourselves are "weak aliases" of Default_Handler
     (an endless loop): a safe place to land if an unexpected event happens.

   HOW IT FITS THE PROJECT
   The symbols _estack, _sidata, _sdata, _edata, _sbss, _ebss are created by
   the linker script stm32g0b1.ld. main() is in main.c. SysTick_Handler and
   USART2_LPUART2_IRQHandler are written in uart.c and replace the weak ones.
   Clock: no setup needed, the chip starts on its 16 MHz HSI oscillator.
   ==================================================================== */
#include <stdint.h>

// Addresses supplied by the linker script (we only use their addresses, not their values).
extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;
int main(void);

// Runs once after every reset. The CPU jumps here through vector table entry 1. Never returns.
void Reset_Handler(void)
{
    uint32_t *src = &_sidata, *dst = &_sdata;   // src = start values in flash, dst = their place in RAM
    while (dst < &_edata) *dst++ = *src++;      // copy .data from flash to RAM, one 32-bit word at a time
    for (dst = &_sbss; dst < &_ebss;) *dst++ = 0;   // clear .bss: gives zero-start variables (ring buffer, stats...)
    main();                                     // hand over to the real program
    for (;;) { }                                // main() should never return; if it does, just stop here
}

// Landing place for any interrupt or fault that has no handler of its own: stops forever.
void Default_Handler(void) { for (;;) { } }

// HardFault triggers a Cortex-M0+ system reset via SCB->AIRCR (VECTKEY 0x05FA | SYSRESETREQ).
void HardFault_Handler(void)
{
    __asm volatile ("dsb" ::: "memory");
    *(volatile uint32_t *)0xE000ED0Cu = 0x05FA0004u;
    __asm volatile ("dsb" ::: "memory");
    for (;;) { }
}

// weak = "use this unless another file defines a real function with the same name".
// alias = this name is just another name for Default_Handler.
void NMI_Handler(void)        __attribute__((weak, alias("Default_Handler")));   // non-maskable interrupt
void SVC_Handler(void)        __attribute__((weak, alias("Default_Handler")));   // supervisor call (unused)
void PendSV_Handler(void)     __attribute__((weak, alias("Default_Handler")));   // OS context switch (unused)
void SysTick_Handler(void)    __attribute__((weak, alias("Default_Handler")));   // replaced by the real one in uart.c
void USART2_LPUART2_IRQHandler(void) __attribute__((weak, alias("Default_Handler")));   // replaced by the real one in uart.c

/* 16 core entries + 32 peripheral IRQs; only USART2 (IRQ 28) is used. */
// section(".isr_vector") + the linker script place this table first in flash (address 0x08000000).
// "used" stops the linker from removing it, since no code refers to it by name.
// Entry order is fixed by the Cortex-M0+ core: 0 initial stack pointer, 1 reset, 2 NMI, 3 HardFault,
// 4-10 reserved, 11 SVCall, 12-13 reserved, 14 PendSV, 15 SysTick, then 16 + IRQ number for peripherals.
__attribute__((section(".isr_vector"), used))
void (*const vectors[16 + 32])(void) = {
    (void (*)(void))&_estack,       // entry 0: top of RAM = where the stack starts (the stack grows downward)
    Reset_Handler, NMI_Handler, HardFault_Handler,
    0, 0, 0, 0, 0, 0, 0,            // entries 4-10: reserved, must be 0
    SVC_Handler, 0, 0,
    PendSV_Handler, SysTick_Handler,
    [16 + 28] = USART2_LPUART2_IRQHandler,   // IRQ 28 = USART2: our serial receive interrupt
};
