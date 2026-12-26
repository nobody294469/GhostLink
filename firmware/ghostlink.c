/* GhostLink Lite receiver: framing, CRC32, ACK/NACK, Stop-and-Wait sequence logic,
   duplicate suppression, 16 KB file buffer, readback and statistics.
   Wire format: docs/PROTOCOL.md */

/* ====================================================================
   ghostlink.c - the protocol brain of the firmware.

   WHAT THIS FILE DOES
   It turns the raw bytes from the serial line into a reliable file transfer.
   Words explained:
   - Frame = one message: A5 5A | VER TYPE SEQ(2) LEN(2) | payload | CRC32(4).
     A5 5A is a fixed "start marker" so we can find the beginning of a frame
     in a stream of bytes. SEQ = sequence number. LEN = payload length.
   - CRC32 = a 32-bit checksum computed from the data. The sender appends it;
     we recompute it. If the two differ, at least one bit changed on the way.
   - ACK = "acknowledge": the receiver says "I got frame number SEQ".
     NACK = "negative acknowledge": "I rejected it", with a reason code.
   - Stop-and-Wait = the sender sends ONE DATA frame, then waits for its ACK
     before sending the next. Simple and reliable. The sequence number
     (0, 1, 2, ...) lets us spot lost, repeated or out-of-order frames.

   HOW IT FITS THE PROJECT
   PC -> USB -> ST-LINK -> UART -> STM32. uart.c collects the bytes in a ring
   buffer; gl_poll() (called from main.c) pulls them out one by one and feeds
   the receive state machine; complete frames are checked and answered here.
   led.c shows the result (long flash = file done, counted blinks = error).
   Replies are sent with uart_write() from uart.c.
   ==================================================================== */
#include "ghostlink.h"
#include "uart.h"
#include <string.h>

/* ---------- counters (STATS_RSP order, see PROTOCOL.md) ---------- */
// The enum gives each counter an index in the stats[] array. The order is also the order
// of the 32-bit values in the STATS reply, so the PC side must know it.
// Meanings, in index order 0..12:
//   S_FRAMES_OK  frames whose CRC was correct      S_CRC_ERR  frames whose CRC was wrong
//   S_INVALID    bad version, too-long length or unknown type
//   S_DUP        duplicate DATA frames (same seq again)     S_SEQ_ERR  DATA with the wrong seq
//   S_TIMEOUT    half-received frames abandoned after 200 ms of silence
//   S_ACKS / S_NACKS  replies sent          S_CHUNKS / S_BYTES  DATA chunks / bytes accepted this session
//   S_DATA_CRC   CRC32 over all accepted payload bytes (filled in when asked)
//   S_RING_DROPS / S_OVERRUNS  bytes lost in uart.c (ring full / hardware overrun)
//   S_COUNT      not a counter: the number of counters (13), used as the array size
enum {
    S_FRAMES_OK, S_CRC_ERR, S_INVALID, S_DUP, S_SEQ_ERR, S_TIMEOUT,
    S_ACKS, S_NACKS, S_CHUNKS, S_BYTES, S_DATA_CRC, S_RING_DROPS, S_OVERRUNS, S_COUNT
};
static uint32_t stats[S_COUNT];

/* ---------- session state ---------- */
// "Session" = one file transfer, from FILE_START (or RESET) until the next one.
static uint16_t expected;          /* next DATA seq we want */
static uint16_t last;              /* last accepted DATA seq */
static uint8_t  have_last;         /* 0 until the first DATA is accepted */
static uint32_t data_crc_state;    /* running CRC over accepted payloads (pre-final-xor) */

// Why a 16 KB buffer: the file must be kept in RAM so it can be read back. 16384 bytes is a
// fixed size we choose at compile time: big enough for a useful test file, small enough
// for the 144 KB of RAM. Fixed = no malloc, no surprise out-of-memory at run time.
static uint8_t  file_buf[GL_FILE_MAX];
static uint32_t file_size;         /* announced by FILE_START */
static uint8_t  file_active;       // 1 once a valid FILE_START has been accepted

/* ---------- receive state machine ---------- */
// State machine = the code remembers "where it is" in a frame and reacts to each new byte.
#define HDR_LEN 6u                 /* VER TYPE SEQ(2) LEN(2) */
static uint8_t  rx_state;          /* 0 wait A5, 1 wait 5A, 2 collecting body */
// body holds everything after A5 5A: header (6) + payload (up to 64) + CRC (4).
static uint8_t  body[HDR_LEN + GL_MAX_PAYLOAD + 4u];
static uint32_t body_len, body_need;   // bytes collected so far / bytes the whole body needs
static uint32_t last_byte_ms;          // millis() when the last byte arrived (for the timeout)

/* ---------- CRC-32/IEEE, bit by bit (no table: small flash, easy to explain) ---------- */
// Updates a running CRC with n more bytes. Inputs: crc = value so far, p = data, n = count.
// Returns the new running value. Standard CRC-32/IEEE (same as zlib/Ethernet), reflected form.
// Bit by bit instead of a 256-entry lookup table: the table would cost 1 KB of flash and the
// loop is only 4 lines, so it is smaller and easy to explain. Speed is no problem at 115200 baud.
static uint32_t crc_update(uint32_t crc, const uint8_t *p, uint32_t n)
{
    while (n--) {
        crc ^= *p++;                                   // mix the next byte into the low 8 bits
        for (int k = 0; k < 8; k++)                    // then process its 8 bits one at a time
            // if the lowest bit is 1: shift right and XOR with the polynomial 0xEDB88320; else just shift
            crc = (crc & 1u) ? (crc >> 1) ^ 0xEDB88320u : crc >> 1;
    }
    return crc;
}

// Computes the complete CRC-32 of a byte array. Inputs: data, len. Returns the checksum.
// Start value 0xFFFFFFFF and final XOR 0xFFFFFFFF are part of the CRC-32 standard.
uint32_t gl_crc32(const uint8_t *data, uint32_t len)
{
    return crc_update(0xFFFFFFFFu, data, len) ^ 0xFFFFFFFFu;
}

// Little-endian helpers: the protocol sends the LOW byte first. put = write a number into a
// byte array, get = read a number from a byte array. (The ARM core is little-endian too,
// but byte-wise code works on any memory alignment and is independent of that.)
static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i)); }
static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t get32(const uint8_t *p) { return p[0] | (p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }

// Builds one complete frame and sends it over the UART.
// Inputs: type = frame type, seq = sequence number (normally copied from the request),
// payload/len = data to send (len may be 0). No return value.
static void send_frame(uint8_t type, uint16_t seq, const uint8_t *payload, uint16_t len)
{
    uint8_t f[2 + HDR_LEN + GL_MAX_PAYLOAD + 4];   // worst case: marker 2 + header 6 + payload 64 + CRC 4
    f[0] = 0xA5; f[1] = 0x5A;                      // start marker
    f[2] = GL_VER; f[3] = type;
    put16(&f[4], seq);
    put16(&f[6], len);
    if (len) memcpy(&f[8], payload, len);
    // The CRC covers the header and payload but NOT the A5 5A marker (hence &f[2]).
    put32(&f[8 + len], gl_crc32(&f[2], HDR_LEN + len));
    uart_write(f, 2u + HDR_LEN + len + 4u);
}

// Send an ACK for frame number seq (no payload) and count it. The LED is not involved: ACK is good news.
static void send_ack(uint16_t seq)  { stats[S_ACKS]++; send_frame(GL_ACK, seq, 0, 0); }
// Send a NACK for frame seq with a one-byte reason code (see NACK_* in ghostlink.h) and count it.
static void send_nack(uint16_t seq, uint8_t reason) { stats[S_NACKS]++; send_frame(GL_NACK, seq, &reason, 1); }

// Forgets the current transfer: sequence numbers, running CRC, file info and counters.
// Called at start-up, on RESET and on a valid FILE_START. No inputs, no return value.
static void session_reset(void)
{
    expected = 0; last = 0; have_last = 0;        // the first DATA frame of a session must have seq 0
    data_crc_state = 0xFFFFFFFFu;                 // CRC start value
    file_size = 0; file_active = 0;
    stats[S_CHUNKS] = 0; stats[S_BYTES] = 0;      // per-session counters; the error counters keep counting
}

// Handles a DATA frame (one chunk of the file) that already passed the CRC check.
// Inputs: seq = its sequence number, p/len = the payload. No return value; it always
// answers with an ACK or a NACK. This is the Stop-and-Wait core.
static void on_data(uint16_t seq, const uint8_t *p, uint16_t len)
{
    if (len == 0) { send_nack(seq, NACK_BAD_RANGE); return; }   /* DATA requires 1..64 bytes */
    if (seq == expected) {                            // exactly the frame we were waiting for
        uint32_t off = stats[S_BYTES];                // bytes stored so far = where this chunk goes
        if (file_active) {
            // Reject data beyond the announced size, so file_buf can never overflow.
            if (off + len > file_size) { send_nack(seq, NACK_TOO_BIG); return; }  /* buffer can never overflow */
            memcpy(&file_buf[off], p, len);
        }
        data_crc_state = crc_update(data_crc_state, p, len);   // keep a running CRC of the whole file
        stats[S_CHUNKS]++;
        stats[S_BYTES] += len;
        last = seq; have_last = 1;                    // remember it, so a repeat can be recognised
        expected++;                                   // now wait for the next sequence number
        send_ack(seq);
    } else if (have_last && seq == last) {
        // Duplicate: the sender repeated the frame we already accepted. That means our ACK
        // was lost or late. We must ACK again (or the sender would retry forever), but we must
        // NOT store the data a second time (the file would be corrupted).
        stats[S_DUP]++;                    /* our ACK was probably lost: re-ACK, do not store again */
        send_ack(seq);
    } else {
        // Neither the expected nor the last one: a frame was skipped or arrived out of order.
        stats[S_SEQ_ERR]++;
        send_nack(seq, NACK_SEQ);
    }
}

// Called when a whole frame has been collected in body[]. Checks the CRC, then does what the
// TYPE asks and sends the reply. No inputs (reads the global body[]), no return value.
// body layout: [0]=VER [1]=TYPE [2..3]=SEQ [4..5]=LEN [6..]=payload, then CRC (4 bytes).
static void frame_done(void)
{
    uint8_t  type = body[1];
    uint16_t seq  = get16(&body[2]);
    uint16_t len  = get16(&body[4]);
    const uint8_t *p = &body[HDR_LEN];                // start of the payload

    // Recompute the CRC over header + payload and compare with the 4 CRC bytes at the end.
    if (gl_crc32(body, HDR_LEN + len) != get32(&body[HDR_LEN + len])) {
        stats[S_CRC_ERR]++;
        send_nack(seq, NACK_CRC);          /* seq here is untrusted */
        // (untrusted: the frame is damaged, so seq may be wrong too; the sender simply retries on timeout)
        return;
    }
    stats[S_FRAMES_OK]++;

    switch (type) {
    case GL_DATA:                          // a chunk of the file
        on_data(seq, p, len);
        break;
    case GL_RESET:                         // PC says: forget everything and start fresh
        session_reset();
        send_ack(seq);
        break;
    case GL_FILE_START: {                  // PC announces a new file; payload = 4-byte file size
        if (len != 4) { send_nack(seq, NACK_BAD_RANGE); break; }        // wrong payload length
        uint32_t size = get32(p);
        if (size == 0) { send_nack(seq, NACK_BAD_RANGE); break; }       // an empty file makes no sense
        if (size > GL_FILE_MAX) { send_nack(seq, NACK_TOO_BIG); break; }   // would not fit in the 16 KB buffer
        session_reset();                                                // new file: start counting from zero
        file_size = size; file_active = 1;
        send_ack(seq);
        break;
    }
    case GL_READ_REQ: {                    // PC asks to read back stored bytes; payload = offset(2) + count(2)
        if (len != 4) { send_nack(seq, NACK_BAD_RANGE); break; }
        uint16_t off = get16(p), cnt = get16(p + 2);
        // Only allow reading bytes we really hold: needs an active file, 1..60 bytes, and the
        // range must end inside the bytes received so far.
        if (!file_active || cnt == 0 || cnt > GL_READ_MAX || (uint32_t)off + cnt > stats[S_BYTES]) {
            send_nack(seq, NACK_BAD_RANGE); break;
        }
        uint8_t r[2 + GL_READ_MAX];
        put16(r, off);                                  // the reply starts with the offset, then the data
        memcpy(&r[2], &file_buf[off], cnt);
        send_frame(GL_READ_RSP, seq, r, (uint16_t)(2 + cnt));
        break;
    }
    case GL_STATS_REQ: {                   // PC asks for the 13 counters
        uint8_t r[S_COUNT * 4];
        stats[S_DATA_CRC] = data_crc_state ^ 0xFFFFFFFFu;   // apply the final XOR to get the real CRC of the file data
        stats[S_RING_DROPS] = uart_ring_drops;               // copy the UART driver's loss counters
        stats[S_OVERRUNS] = uart_overruns;
        for (int i = 0; i < S_COUNT; i++) put32(&r[i * 4], stats[i]);   // 13 values x 4 bytes, little-endian
        send_frame(GL_STATS_RSP, seq, r, sizeof r);
        break;
    }
    default:                               // valid CRC but a TYPE we do not know
        stats[S_INVALID]++;
        send_nack(seq, NACK_UNKNOWN_TYPE);
        break;
    }
}

// Feeds ONE received byte into the frame state machine. Called by gl_poll() for every byte.
// Input: b = the byte. No return value; calls frame_done() when a whole frame is ready.
static void on_byte(uint8_t b)
{
    switch (rx_state) {
    case 0:                                    // hunting for the first marker byte
        if (b == 0xA5) rx_state = 1;
        break;
    case 1:                                    // got A5, expecting 5A
        if (b == 0x5A) { rx_state = 2; body_len = 0; body_need = HDR_LEN; }   // marker complete: start collecting
        else if (b != 0xA5) rx_state = 0;      /* A5 A5 5A still syncs */
        // (a second A5 keeps us in state 1, because it may be the real start of the marker)
        break;
    default:                                   // state 2: collecting the body
        body[body_len++] = b;
        if (body_len == HDR_LEN) {             // the 6 header bytes are complete: LEN is now known
            uint16_t len = get16(&body[4]);
            if (body[0] != GL_VER || len > GL_MAX_PAYLOAD) {
                // Bad version or impossible length. We cannot know where this frame ends, so we
                // cannot trust SEQ either and sending a NACK would be guesswork. Stay silent, count it,
                // and go back to hunting for A5 5A. The sender's timeout will trigger a retry.
                stats[S_INVALID]++;            /* frame end unknown, so stay silent */
                rx_state = 0;
                return;
            }
            body_need = HDR_LEN + len + 4u;    // header + payload + 4 CRC bytes
        }
        if (body_len == body_need) {           // all bytes of the frame have arrived
            rx_state = 0;                      // be ready for the next frame first ...
            frame_done();                      // ... then check and answer this one
        }
        break;
    }
}

// Initialises the protocol layer. Called once from main(). No inputs, no return value.
// Runs a CRC self-test with the standard check string "123456789" (the CRC-32 of it must be
// 0xCBF43926). If our CRC code were wrong, every frame would fail, so we say so at once.
void gl_init(void)
{
    session_reset();
    if (gl_crc32((const uint8_t *)"123456789", 9) != 0xCBF43926u) {
        uart_puts("GHOSTLINK CRC SELFTEST FAIL\r\n");
        return;
    }
    uart_puts("GHOSTLINK READY\r\n");           // text the PC can look for to know the board is alive
}

// Called again and again from the main loop. Moves bytes from the UART ring buffer into the
// state machine and handles the partial-frame timeout. No inputs, no return value.
void gl_poll(void)
{
    uint8_t b;
    while (uart_read(&b)) {                    // keep going until the ring buffer is empty
        last_byte_ms = millis();               // note when the last byte came in
        on_byte(b);
    }
    // Timeout: if we are in the middle of a frame and nothing arrived for 200 ms, the rest was
    // lost. Give up on it, so the next real frame is not glued to the old half-frame.
    // The subtraction with (uint32_t) also works when the millisecond counter wraps around.
    if (rx_state != 0 && (uint32_t)(millis() - last_byte_ms) > GL_FRAME_TIMEOUT_MS) {
        stats[S_TIMEOUT]++;                    /* partial frame abandoned */
        rx_state = 0;
    }
}
