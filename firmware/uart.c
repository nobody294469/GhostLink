/* USART2 driver: RX by interrupt into a 256-byte ring buffer, TX by polling.
   Also SysTick millisecond counter used for the partial-frame timeout. */

/* ====================================================================
   uart.c - serial port driver and 1 ms clock.

   WHAT THIS FILE DOES
   1. Receiving (RX): every byte that arrives on USART2 triggers an
      INTERRUPT. Interrupt = the hardware stops the main loop for a moment
      and runs a special function (the "handler"), then the main loop
      continues exactly where it was. The handler stores the byte in a
      RING BUFFER (see below). The main loop reads from it later.
   2. Sending (TX): by POLLING. Polling = the code simply waits in a loop
      and keeps checking a status flag until the hardware is ready.
   3. Time: SysTick fires an interrupt every 1 ms and we count them, so
      other files can ask "how many ms have passed?" with millis().

   WHY A RING BUFFER?
   At 115200 baud a new byte arrives about every 87 microseconds. The main
   loop may be busy (sending a reply, blinking the LED) and would miss
   bytes. The interrupt is fast, so it parks each byte in a 256-byte FIFO
   array. "Ring" = when the end is reached, the index wraps to 0.
   head = where the interrupt writes next (only the interrupt changes it).
   tail = where the main loop reads next (only the main loop changes it).
   Because each index has only ONE writer, no locking is needed.
   head == tail means empty. One slot is always left unused so that
   "full" (head just behind tail) can be told apart from "empty".

   HOW IT FITS THE PROJECT
   PC -> USB -> ST-LINK -> UART (USART2, PA2 TX / PA3 RX, 115200 8N1) -> STM32.
   Used by ghostlink.c (reads bytes, sends replies, calls millis()) and
   main.c (calls uart_init()). led.c also uses millis(). Register names
   come from board.h. The handlers' names must match startup.c's vector
   table, which is how the chip finds them.
   ==================================================================== */
#include "uart.h"
#include "board.h"

#define RING_SIZE 256u            // number of slots in the ring buffer (one stays empty, so 255 bytes usable)

static volatile uint8_t ring[RING_SIZE];   // the buffer itself
static volatile uint16_t head;          /* written by the interrupt */
static volatile uint16_t tail;          /* read by the main loop */
static volatile uint32_t ms_ticks;      // milliseconds since start, counted by SysTick

volatile uint32_t uart_ring_drops;      // how many bytes were lost because the ring was full
volatile uint32_t uart_overruns;        // how many bytes the hardware lost (ORE)
volatile uint32_t uart_framing_errors;  // USART2 Framing Errors (FE)
volatile uint32_t uart_noise_errors;    // USART2 Noise Errors (NE)
volatile uint32_t uart_parity_errors;   // USART2 Parity Errors (PE)

// SysTick interrupt handler: runs every 1 ms (set up in uart_init).
// Called by hardware, never by our code. Just adds 1 to the millisecond counter.
void SysTick_Handler(void) { ms_ticks++; }

// Returns the number of milliseconds since uart_init() started SysTick.
// Used for timeouts and button debounce. (32-bit: wraps after about 49 days.)
uint32_t millis(void) { return ms_ticks; }

// USART2 interrupt handler: runs by hardware whenever USART2 raises its interrupt
// (here: a byte has arrived, or an overrun happened). Name is fixed by the vector
// table in startup.c. No inputs, no return value. Keep it short: it blocks the main loop.
void USART2_LPUART2_IRQHandler(void)
{
    uint32_t isr = USART2_ISR;           // take one snapshot of the status flags
    if (isr & USART_ISR_ORE) {           /* hardware overrun: a byte was lost before we read it */
        USART2_ICR = USART_ICR_ORECF;    // clear the flag, otherwise the interrupt would fire again at once
        uart_overruns++;                 // remember it so the STATS reply can show it
    }
    if (isr & USART_ISR_FE) {            /* framing error (missing/invalid stop bit) */
        USART2_ICR = USART_ICR_FECF;
        uart_framing_errors++;
    }
    if (isr & USART_ISR_NE) {            /* noise detected on RX line */
        USART2_ICR = USART_ICR_NECF;
        uart_noise_errors++;
    }
    if (isr & USART_ISR_PE) {            /* parity error */
        USART2_ICR = USART_ICR_PECF;
        uart_parity_errors++;
    }
    if (isr & USART_ISR_RXNE) {          // RXNE = a received byte is waiting in RDR
        uint8_t b = (uint8_t)USART2_RDR;  /* reading RDR clears RXNE */
        uint16_t next = (uint16_t)((head + 1u) % RING_SIZE);   // slot after head, wrapping 255 -> 0
        if (next == tail) {              // moving head there would hit tail = buffer is full
            uart_ring_drops++;            /* ring full: drop and count */
        } else {
            ring[head] = b;              // store the byte first ...
            head = next;                 // ... then publish it, so the reader never sees a half-written slot
        }
    }
}

// Sets up USART2 (115200 8N1 on PA2/PA3), the interrupt, and the 1 ms SysTick.
// Called once from main() before anything else. No inputs, no return value.
void uart_init(void)
{
    RCC_IOPENR  |= 1u << 0;              /* GPIOA clock */
    RCC_APBENR1 |= 1u << 17;             /* USART2 clock */

    /* PA2, PA3 -> alternate function mode (10), AF1 */
    // MODER has 2 bits per pin: PA2 = bits 5:4, PA3 = bits 7:6. Clear them, then write binary 10.
    GPIOA_MODER = (GPIOA_MODER & ~((3u << 4) | (3u << 6))) | (2u << 4) | (2u << 6);
    // AFRL has 4 bits per pin: PA2 = bits 11:8, PA3 = bits 15:12. Write 1 = AF1 = USART2.
    GPIOA_AFRL  = (GPIOA_AFRL & ~((0xFu << 8) | (0xFu << 12))) | (1u << 8) | (1u << 12);

    // Baud rate divider = 16 MHz / 115200 = 138.9, rounded to 139 (the "+ UART_BAUD/2" does the rounding).
    USART2_BRR = (SYSCLK_HZ + UART_BAUD / 2u) / UART_BAUD;   /* 139 -> 115108 baud, 0.08% error */
    // Turn on: transmitter (TE), receiver (RE), RXNE/ORE interrupt (RXNEIE), parity error interrupt (PEIE), and USART (UE).
    USART2_CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_PEIE | USART_CR1_UE;
    // Enable Error Interrupt (EIE) for FE, NE, and ORE.
    USART2_CR3 = USART_CR3_EIE;

    // Let the interrupt controller (NVIC) pass IRQ 28 (USART2) to the CPU.
    NVIC_ISER0 = 1u << USART2_IRQn;

    // SysTick counts down from RVR to 0 and then fires. 16000 clock ticks at 16 MHz = 1 ms,
    // and the counter needs one tick to reload, hence "- 1" (reload value 15999).
    SYST_RVR = SYSCLK_HZ / 1000u - 1u;   /* 1 ms tick */
    SYST_CVR = 0;                        // clear the current count so the first period is full length
    SYST_CSR = 7u;                        /* processor clock, interrupt, enable */
    // 7 = binary 111: bit 0 enable the counter, bit 1 raise an interrupt at 0, bit 2 use the CPU clock.
    irq_enable();                        // finally allow interrupts globally (CPU instruction CPSIE)
}

// Takes one received byte out of the ring buffer. Called from the main loop (via gl_poll).
// Input: b = where to store the byte. Returns 1 if a byte was delivered, 0 if the buffer is empty.
int uart_read(uint8_t *b)
{
    if (tail == head) return 0;          // nothing new: the reader has caught up with the writer
    *b = ring[tail];                     // copy the oldest byte out
    tail = (uint16_t)((tail + 1u) % RING_SIZE);   // free that slot (wrap around at the end)
    return 1;
}

// Sends len bytes, one by one, and returns only when the last bit has left the wire.
// Inputs: data = bytes to send, len = how many. No return value. Blocking (polling) on purpose:
// replies are short, so simple waiting is easier to explain than a TX interrupt.
// Incoming bytes are still caught by the RX interrupt while we wait.
void uart_write(const uint8_t *data, uint32_t len)
{
    for (uint32_t i = 0; i < len; i++) {
        while (!(USART2_ISR & USART_ISR_TXE)) { }   // wait until TDR is empty (hardware took the previous byte)
        USART2_TDR = data[i];                       // writing TDR starts sending this byte
    }
    while (!(USART2_ISR & USART_ISR_TC)) { }        // wait for TC so the last byte is fully sent before we return
}

// Sends a text string such as "GHOSTLINK READY\r\n". Input: s = zero-terminated string.
// No return value. Sends one character at a time through uart_write().
void uart_puts(const char *s)
{
    uint32_t len = 0;
    while (s[len]) len++;
    if (len) uart_write((const uint8_t *)s, len);
}
