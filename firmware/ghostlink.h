/* ====================================================================
   ghostlink.h - constants and public functions of the GhostLink protocol.

   GhostLink = our own simple message protocol for sending a file from the PC
   to the STM32 over the serial line (PC -> USB -> ST-LINK -> UART -> STM32).
   Every message is a "frame":
     A5 5A | VER TYPE SEQ(2) LEN(2) | payload (0..64 bytes) | CRC32 (4)
   All numbers longer than one byte are sent little-endian (low byte first).
   The CRC covers VER..payload. The implementation is in ghostlink.c.
   ==================================================================== */
#ifndef GHOSTLINK_H
#define GHOSTLINK_H
#include <stdint.h>

#define GL_VER          1u        // protocol version byte; frames with another version are ignored
#define GL_MAX_PAYLOAD  64u       // largest payload in one frame (keeps the RAM buffers small)
#define GL_FILE_MAX     16384u    // largest file we accept: 16 KB (fixed buffer in RAM)
#define GL_READ_MAX     60u       // most bytes one READ request may ask for (reply = 2 + 60 <= 64 payload)
#define GL_FRAME_TIMEOUT_MS 200u  // a half-received frame is abandoned after 200 ms of silence

// Frame types (the TYPE byte). Requests and their answers are grouped together.
enum {
    GL_DATA = 0x01, GL_ACK = 0x02, GL_NACK = 0x03,    // file chunk; "got it"; "rejected" (+ reason)
    GL_STATS_REQ = 0x10, GL_STATS_RSP = 0x11,         // ask for counters; the counters
    GL_RESET = 0x20, GL_FILE_START = 0x30,            // forget the session; announce a file size
    GL_READ_REQ = 0x40, GL_READ_RSP = 0x41            // read back stored bytes; the bytes
};

// NACK reason codes (sent as the one payload byte of a NACK frame).
// The numbers are not consecutive: they are fixed by the protocol document.
// NACK_CRC = 1: checksum mismatch, the frame was damaged.   NACK_UNKNOWN_TYPE = 4: TYPE byte not known.
// NACK_SEQ = 6: DATA with the wrong sequence number.   NACK_TOO_BIG = 7: file over 16 KB, or more data than announced.
// NACK_BAD_RANGE = 8: bad length in FILE_START/READ_REQ, or reading bytes we do not hold.
enum {
    NACK_CRC = 1, NACK_UNKNOWN_TYPE = 4, NACK_SEQ = 6, NACK_TOO_BIG = 7, NACK_BAD_RANGE = 8
};

uint32_t gl_crc32(const uint8_t *data, uint32_t len);   // CRC-32 checksum of a byte array
void gl_init(void);       // reset state and run a self-test; call once at start
void gl_poll(void);       // process received bytes; call again and again from the main loop

#endif
