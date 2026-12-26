/* ====================================================================
   uart.h - public interface of the serial (UART) driver in uart.c.

   Other files (ghostlink.c, led.c, main.c) include this header to use the
   serial port and the millisecond clock. Path of the data:
   PC -> USB -> ST-LINK -> UART (USART2) -> STM32.
   ==================================================================== */
#ifndef UART_H
#define UART_H
#include <stdint.h>

// Counters of lost data. extern = the variable lives in uart.c; ghostlink.c
// reads them and reports them in the STATS reply. volatile = the interrupt
// changes them behind the compiler's back.
extern volatile uint32_t uart_ring_drops;     // bytes thrown away because the ring buffer was full
extern volatile uint32_t uart_overruns;       // bytes lost due to hardware Overrun Error (ORE)
extern volatile uint32_t uart_framing_errors; // USART2 Framing Errors (FE)
extern volatile uint32_t uart_noise_errors;   // USART2 Noise Errors (NE)
extern volatile uint32_t uart_parity_errors;  // USART2 Parity Errors (PE)

void uart_init(void);                             // set up USART2 + SysTick; call once at start
int  uart_read(uint8_t *b);                       /* 1 if a byte was taken from the ring */
void uart_write(const uint8_t *data, uint32_t len);   // send bytes, waits until all are sent
void uart_puts(const char *s);                    // send a text string (without the final 0)
uint32_t millis(void);                            // milliseconds since start (SysTick counter)

#endif
