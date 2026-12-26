/* Minimal register map for STM32G0B1RE (NUCLEO-G0B1RE). Bare metal: no HAL needed.
   Addresses from RM0444. Clock after reset: HSI16, SYSCLK = PCLK = 16 MHz. */

/* ====================================================================
   board.h - the "map" of the chip's hardware.

   WHAT THIS FILE DOES
   - Gives a readable name to every hardware register we use.
   - A register = a memory address that controls hardware. Writing a
     number there changes how a peripheral behaves; reading it shows
     the peripheral's state.
   - Bare metal = no operating system and no vendor library (no HAL).
     We talk to the chip directly through these addresses. The numbers
     come from the chip's Reference Manual RM0444.

   BOARD AND CHIP
   - Board: NUCLEO-G0B1RE. Chip: STM32G0B1RE (ARM Cortex-M0+ core).
   - Clock: after reset the chip runs from its internal 16 MHz RC
     oscillator (HSI16), so the CPU clock and the peripheral clock
     are both 16 MHz. We never change this.

   HOW IT FITS THE PROJECT
   Data path: PC -> USB -> ST-LINK -> UART -> STM32.
   - ST-LINK = the programmer chip on the Nucleo board. It also acts as
     a USB "virtual COM port" and forwards the bytes to the STM32's
     USART2 pins (PA2 = TX, PA3 = RX).
   - UART = a simple serial line (one wire for each direction).
   This file is included by uart.c (and so indirectly serves
   the whole firmware). It contains only definitions, no code that runs.
   ==================================================================== */

#ifndef BOARD_H
#define BOARD_H
#include <stdint.h>

// REG(addr) turns a plain number into "the 32-bit register at that address".
// volatile = tell the compiler the value can change by itself (hardware),
// so it must really read/write it every time and never skip or reorder it.
#define REG(addr) (*(volatile uint32_t *)(addr))

/* RCC */
// RCC = Reset and Clock Control. Every peripheral is switched OFF (no clock)
// after reset to save power; we must turn its clock on before using it.
#define RCC_BASE      0x40021000u
#define RCC_IOPENR    REG(RCC_BASE + 0x34)   // enable clocks of the GPIO ports (bit 0 = port A, bit 2 = port C)
#define RCC_APBENR1   REG(RCC_BASE + 0x3C)   // enable clocks of peripherals (bit 17 = USART2)

/* GPIOA */
// GPIO = General Purpose Input/Output = the chip's pins, grouped in ports (A, B, C...).
#define GPIOA_BASE    0x50000000u
#define GPIOA_MODER   REG(GPIOA_BASE + 0x00)  // pin mode, 2 bits per pin (00 input, 01 output, 10 alternate function, 11 analog)
#define GPIOA_AFRL    REG(GPIOA_BASE + 0x20)  // alternate-function number, 4 bits per pin for pins 0-7

/* USART2 (PA2 TX, PA3 RX, AF1) -> ST-LINK virtual COM port */
// USART2 = the serial peripheral wired to the ST-LINK. AF1 = "alternate function 1":
// a pin can serve several jobs; AF1 on PA2/PA3 hands them to USART2.
#define USART2_BASE   0x40004400u
#define USART2_CR1    REG(USART2_BASE + 0x00) // Control Register 1: switches (enable, TX, RX, interrupts)
#define USART2_CR3    REG(USART2_BASE + 0x08) // Control Register 3: error interrupt enable (EIE)
#define USART2_BRR    REG(USART2_BASE + 0x0C) // Baud Rate Register: sets the speed
#define USART2_ISR    REG(USART2_BASE + 0x1C) // Interrupt and Status Register: read-only flags
#define USART2_ICR    REG(USART2_BASE + 0x20) // Interrupt Clear Register: write 1 to clear a flag
#define USART2_RDR    REG(USART2_BASE + 0x24) // Receive Data Register: the byte that just arrived
#define USART2_TDR    REG(USART2_BASE + 0x28) // Transmit Data Register: write a byte here to send it

// Bit masks for the registers above. (1u << n) = a number with only bit n set.
#define USART_CR1_UE     (1u << 0)  // UE = USART Enable (master on/off switch)
#define USART_CR1_RE     (1u << 2)  // RE = Receiver Enable
#define USART_CR1_TE     (1u << 3)  // TE = Transmitter Enable
#define USART_CR1_RXNEIE (1u << 5)  // RXNE Interrupt Enable: raise an interrupt when a byte arrives
#define USART_CR1_PEIE   (1u << 8)  // PEIE = Parity Error Interrupt Enable
#define USART_CR3_EIE    (1u << 0)  // EIE = Error Interrupt Enable (FE, NE, ORE)
#define USART_ISR_PE     (1u << 0)  // PE = Parity Error
#define USART_ISR_FE     (1u << 1)  // FE = Framing Error
#define USART_ISR_NE     (1u << 2)  // NE = Noise Detection Flag
#define USART_ISR_ORE    (1u << 3)  // ORE = Overrun Error: a new byte arrived before the old one was read
#define USART_ISR_RXNE   (1u << 5)  // RXNE = Receive register Not Empty: a byte is waiting in RDR
#define USART_ISR_TC     (1u << 6)  // TC = Transmission Complete: last bit has left the wire
#define USART_ISR_TXE    (1u << 7)  // TXE = Transmit register Empty: safe to write the next byte to TDR
#define USART_ICR_PECF   (1u << 0)  // PECF = clear Parity Error flag
#define USART_ICR_FECF   (1u << 1)  // FECF = clear Framing Error flag
#define USART_ICR_NECF   (1u << 2)  // NECF = clear Noise flag
#define USART_ICR_ORECF  (1u << 3)  // ORECF = clear Overrun flag

// IRQ = interrupt request line number. Each peripheral has its own number.
// An interrupt = the hardware pauses the main code to run a special function.
#define USART2_IRQn   28u  /* USART2_LPUART2 */
// NVIC = the interrupt controller. Writing a 1 to bit n of ISER0 enables IRQ number n.
#define NVIC_ISER0    REG(0xE000E100u)

/* SysTick */
// SysTick = a small timer built into every Cortex-M core. We use it as a 1 ms clock.
#define SYST_CSR      REG(0xE000E010u)   // Control and Status: enable, interrupt, clock source
#define SYST_RVR      REG(0xE000E014u)   // Reload Value: the counter counts down from this to 0, then repeats
#define SYST_CVR      REG(0xE000E018u)   // Current Value: writing any number clears the counter

/* IWDG (Independent Watchdog, clocked by ~32 kHz LSI) */
#define IWDG_BASE     0x40003000u
#define IWDG_KR       REG(IWDG_BASE + 0x00)
#define IWDG_PR       REG(IWDG_BASE + 0x04)
#define IWDG_RLR      REG(IWDG_BASE + 0x08)
#define IWDG_SR       REG(IWDG_BASE + 0x0C)

#define SYSCLK_HZ     16000000u   // CPU clock speed: 16 MHz (HSI16)
#define UART_BAUD     115200u     // serial speed in bits per second (8N1: 8 data bits, no parity, 1 stop bit)

// CPSIE = CPU instruction that switches ALL interrupts on.
// "memory" tells the compiler not to move memory accesses across this line.
// static inline = tiny helper copied into the caller, no real function call.
static inline void irq_enable(void)  { __asm volatile ("cpsie i" ::: "memory"); }

// Start IWDG with ~2.0 s nominal timeout (32 kHz LSI / 64 = 500 Hz, RLR = 999 -> 1000 ticks = 2.0 s).
static inline void iwdg_init(void)
{
    IWDG_KR = 0xCCCCu;
    IWDG_KR = 0x5555u;
    IWDG_PR = 4u;      /* /64 prescaler */
    IWDG_RLR = 999u;   /* 1000 * 2 ms = 2.0 s nominal */
    while (IWDG_SR != 0u) { }
    IWDG_KR = 0xAAAAu;
}

static inline void iwdg_kick(void) { IWDG_KR = 0xAAAAu; }

#endif
