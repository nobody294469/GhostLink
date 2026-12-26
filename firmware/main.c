/* ====================================================================
   main.c - the entry point. Starts everything, then loops forever.

   Flow: the chip resets -> Reset_Handler (startup.c) prepares memory -> main().
   Project path: PC -> USB -> ST-LINK -> UART -> STM32 (this program).
   It uses uart.c (serial + clock), led.c (status LED) and ghostlink.c (protocol).
   There is no operating system: this one loop is the whole "scheduler".
   ==================================================================== */
#include "uart.h"
#include "ghostlink.h"

int main(void)
{
    uart_init();      // serial port, RX/error interrupts and 1 ms SysTick
    gl_init();        // reset protocol state, run CRC self-test, print "GHOSTLINK READY"
    for (;;) {        // endless loop: an embedded program must never return
        gl_poll();    // take bytes from the ring buffer and handle complete frames
    }
}
