# =====================================================================
# gl_protocol.py  -  the "language" the PC and the STM32 board speak
# =====================================================================
# WHAT THIS FILE DOES
#   It defines the packet format (a "frame"), builds frames to send
#   (encode) and turns the bytes that come back into packets again
#   (StreamParser). It never touches the serial port itself: it only
#   works on bytes. That makes it easy to test without any hardware.
#
# HOW IT FITS IN THE PROJECT
#   PC app -> USB -> ST-LINK -> UART -> STM32 board (NUCLEO-G0B1RE)
#   (UART = a simple serial wire. Here: 115200 baud = 115200 bits per
#   second, 8 data bits, no parity, 1 stop bit, written "8N1".)
#   Every message in both directions is one frame made by this file.
#   The firmware (the C code on the board) uses the same frame format.
#
# WHO USES THIS FILE
#   gl_sender, gl_file, gl_faults, ghostlink_app, hw_test, led_probe
#   and test_offline all import it (usually as "gp").
#
# FRAME LAYOUT (numbers longer than 1 byte are little-endian, which
# means the lowest byte is sent first):
#   A5 5A | VER | TYPE | SEQ (2 bytes) | LEN (2 bytes) | DATA 0..64 | CRC32 (4 bytes)
#   A5 5A = start marker. It tells the receiver where a frame begins.
#   VER   = protocol version (always 1 here).
#   TYPE  = what kind of message this is (DATA, ACK, NACK, ...).
#   SEQ   = sequence number. It counts frames so that a lost, repeated
#           or out-of-order frame can be noticed.
#   LEN   = how many DATA (payload) bytes follow. At most 64.
#   DATA  = the payload: the actual content of the message.
#   CRC32 = a check value over VER..DATA. If even one bit changes on the
#           wire, the CRC no longer matches and the frame is rejected.
# =====================================================================
"""GhostLink wire protocol: constants, CRC32, encode(), StreamParser.

Frame (little-endian):
    A5 5A | VER(1) | TYPE(1) | SEQ(u16) | LEN(u16, 0..64) | PAYLOAD | CRC32(u32)
CRC32 (zlib / IEEE) covers VER..PAYLOAD, not the start marker.
"""
# Library helpers we use:
#   struct = turns numbers into bytes and bytes back into numbers.
#   zlib   = gives us the CRC32 calculation.
#   dataclass = a shortcut that writes the boring __init__ of a simple
#               "data holder" class for us.
import struct
import zlib
from dataclasses import dataclass

# START = the 2-byte marker at the beginning of every frame.
# The receiver searches the byte stream for A5 5A to find a frame.
START = b"\xA5\x5A"
# Protocol version byte. A frame with another version is rejected.
VERSION = 1
# The most data bytes one frame can carry (the board's buffers are sized for this).
MAX_PAYLOAD = 64
# The header is VER(1) + TYPE(1) + SEQ(2) + LEN(2) = 6 bytes.
# (The start marker is not counted as part of the header.)
HEADER_LEN = 6          # VER, TYPE, SEQ(2), LEN(2)
# Bytes in a frame that are not payload: 2 marker + 6 header + 4 CRC = 12.
OVERHEAD = 2 + HEADER_LEN + 4

# TYPE byte values (what each message means):
#   DATA       = one chunk of the file, PC -> board
#   ACK        = "OK, I got it" (board -> PC)
#   NACK       = "Bad, I refuse it"; the first payload byte is a reason code
#   STATS_REQ  = PC asks for the board's counters, STATS_RSP = the answer
#   RESET      = start a new session (clears the per-file counters)
#   FILE_START = tells the board how big the file will be
#   READ_REQ   = PC asks to read stored bytes back, READ_RSP = the answer
# Message types
DATA = 0x01
ACK = 0x02
NACK = 0x03
STATS_REQ = 0x10
STATS_RSP = 0x11
RESET = 0x20
FILE_START = 0x30
READ_REQ = 0x40
READ_RSP = 0x41

# Lookup table: type number -> readable name. Only used to make log text nice.
TYPE_NAMES = {
    DATA: "DATA", ACK: "ACK", NACK: "NACK", STATS_REQ: "STATS_REQ",
    STATS_RSP: "STATS_RSP", RESET: "RESET", FILE_START: "FILE_START",
    READ_REQ: "READ_REQ", READ_RSP: "READ_RSP",
}

# NACK reason codes
# NACK reason codes. The first payload byte of a NACK tells the PC WHY
# the board refused a frame (only the codes this PC code uses are listed):
#   1 = CRC mismatch  : the frame was damaged on the wire -> PC resends it
#   4 = unknown type  : the board does not know this TYPE
#   6 = wrong sequence: this is not the SEQ the board expects next
#   7 = too big       : e.g. a file larger than the board's 16 KB buffer
#   8 = bad range     : e.g. reading outside the stored file
NACK_CRC = 1
NACK_UNKNOWN_TYPE = 4
NACK_BAD_SEQ = 6
NACK_TOO_BIG = 7
NACK_BAD_RANGE = 8

# Readable text for each NACK code. Used in error messages only.
NACK_NAMES = {
    NACK_CRC: "CRC mismatch",
    NACK_UNKNOWN_TYPE: "unknown type",
    NACK_BAD_SEQ: "unexpected seq",
    NACK_TOO_BIG: "too big",
    NACK_BAD_RANGE: "bad range",
}

# Board limits. The board keeps the received file in a 16 KB (16384 byte)
# buffer, so a bigger file is refused (NACK 7). A readback reply
# (READ_RSP) carries at most 60 data bytes, so reading a file back takes
# many requests.
MAX_FILE_SIZE = 16384
MAX_READ = 60

# STATS = the counters the board keeps. The reply is 13 numbers of 4 bytes
# each (u32 = unsigned 32-bit) = 52 bytes. The numbers have no names on
# the wire, so this list MUST be in exactly the same order as in the
# firmware. Meaning of the fields:
#   frames_ok        = frames that passed all checks
#   crc_errors       = frames rejected because the CRC did not match
#   invalid_packets  = frames with a bad version, length or unknown type
#   duplicates       = a chunk repeated (same SEQ as the last one):
#                      the board ACKs it again but does not store it twice
#   seq_errors       = frames with the wrong sequence number
#   timeouts         = board-side timeouts (a frame that never finished)
#   acks_sent / nacks_sent = how many OK / refuse replies the board sent
#   stored_chunks / stored_bytes = what is stored in the file buffer
#   data_crc         = running CRC32 over all stored payload bytes
#   ring_drops, uart_overruns = bytes lost inside the board's receive
#                      buffer or UART hardware (should stay 0)
# STATS_RSP: 13 x u32, in this exact order
STATS_FIELDS = [
    "frames_ok", "crc_errors", "invalid_packets", "duplicates", "seq_errors",
    "timeouts", "acks_sent", "nacks_sent", "stored_chunks", "stored_bytes",
    "data_crc", "ring_drops", "uart_overruns",
]
# These three describe the CURRENT file only, so RESET sets them back to
# 0 and we show them as they are. The other counters keep counting since
# the board started, so for them we show "after minus before"
# (see diff_stats below).
# Counters that RESET clears (per-file values, shown as absolute numbers)
PER_FILE_FIELDS = ["stored_chunks", "stored_bytes", "data_crc"]


# crc32(data) -> number. Calculates the CRC32 check value of some bytes.
# "& 0xFFFFFFFF" keeps the answer an unsigned 32-bit number. It is the
# same CRC (IEEE 802.3) the firmware uses, so both sides agree. Known
# test value: crc32(b"123456789") must be 0xCBF43926.
def crc32(data):
    """CRC-32/IEEE, same as zlib. crc32(b'123456789') == 0xCBF43926."""
    return zlib.crc32(data) & 0xFFFFFFFF


# encode(ptype, seq, payload) -> bytes of one complete frame.
# Called by the sender every time it wants to send something.
# Inputs : message type, sequence number, optional payload (max 64 bytes).
# Output : START + header + payload + CRC32, ready to write to the port.
def encode(ptype, seq, payload=b""):
    """Build one complete frame as bytes."""
    # Make sure it is really bytes (the caller may have passed a bytearray).
    payload = bytes(payload)
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload longer than 64 bytes")
    # body = VER TYPE SEQ LEN + payload. "<BBHH" means: little-endian, then
    # 1 byte, 1 byte, 2 bytes, 2 bytes. "seq & 0xFFFF" wraps SEQ to 16 bits.
    body = struct.pack("<BBHH", VERSION, ptype, seq & 0xFFFF, len(payload)) + payload
    # The CRC is calculated over the body only (not the start marker) and
    # added at the end as 4 bytes ("<I" = one little-endian 4-byte number).
    return START + body + struct.pack("<I", crc32(body))


# Packet = one decoded frame (type, sequence number, payload).
# @dataclass writes the constructor for us. StreamParser creates these.
@dataclass
class Packet:
    ptype: int
    seq: int
    payload: bytes

    # The readable name of the type, e.g. 'ACK'. Unknown types are shown as hex.
    @property
    def name(self):
        return TYPE_NAMES.get(self.ptype, "0x%02X" % self.ptype)

    # For a NACK: the reason code (first payload byte). For any other packet: None.
    @property
    def nack_reason(self):
        if self.ptype == NACK and len(self.payload) >= 1:
            return self.payload[0]
        return None

    # Text used when a packet is printed or put in a log line.
    def __str__(self):
        text = "%s seq=%d len=%d" % (self.name, self.seq, len(self.payload))
        if self.ptype == NACK:
            text += " reason=%s" % self.nack_reason
        return text


# StreamParser: why do we need it?
# The serial port gives us bytes in random pieces. One read can contain
# half a frame, or two frames, or the plain-text boot banner of the
# board. The parser keeps the unfinished bytes in a buffer and cuts out
# complete, valid frames. Used by gl_sender._poll() for every read.
class StreamParser:
    """Turns an arbitrary byte stream into Packets.

    Bytes may arrive split or several frames at once. Anything that is not a
    valid frame (e.g. the plain-text boot banner) is skipped. A bad frame
    (wrong VER, LEN > 64, CRC mismatch) skips 2 bytes and searches again.
    """

    # buf        = bytes received but not yet turned into packets
    # bad_frames = how many invalid frames were skipped (useful in tests)
    def __init__(self):
        self.buf = bytearray()
        self.bad_frames = 0

    # feed(data) -> list of Packets.
    # Call it with whatever bytes just arrived. It returns every complete,
    # valid packet that can be cut out now (maybe none, one or several).
    # The rest stays in the buffer until the next call.
    def feed(self, data):
        self.buf += data
        packets = []
        while True:
            # Look for the A5 5A marker in the bytes we have.
            start = self.buf.find(START)
            # No marker anywhere: the buffer holds nothing useful, so throw it away.
            # Exception: a lone A5 at the very end is kept, because the 5A may arrive
            # in the next read (a marker can be split across two reads).
            if start < 0:
                # keep a trailing A5, it may be the first half of a marker
                if self.buf.endswith(b"\xA5"):
                    del self.buf[:-1]
                else:
                    self.buf.clear()
                break
            # Bytes before the marker are junk (for example the boot banner text). Delete them.
            if start > 0:
                del self.buf[:start]          # drop junk / banner text
            # Not even the full header is here yet. Stop and wait for more bytes.
            if len(self.buf) < 2 + HEADER_LEN:
                break                         # wait for the header
            # Read the 6 header bytes (they start after the 2 marker bytes).
            ver, ptype, seq, length = struct.unpack_from("<BBHH", self.buf, 2)
            # The header makes no sense, so this A5 5A was probably not a real frame
            # start (or the header is damaged). Count it and skip only the 2 marker
            # bytes, then search again. We do NOT skip the whole frame, because LEN
            # itself may be wrong and a real frame might start inside these bytes.
            # This "skip 2 bytes and look for the next marker" is called resync.
            if ver != VERSION or length > MAX_PAYLOAD:
                self.bad_frames += 1
                del self.buf[:2]
                continue
            # Total size of this frame in bytes.
            total = OVERHEAD + length
            # The frame is not complete yet: wait for the rest.
            if len(self.buf) < total:
                break                         # wait for the rest
            # body = the part the CRC covers: header + payload.
            body = bytes(self.buf[2:2 + HEADER_LEN + length])
            # rx_crc = the CRC the sender wrote at the end. The comma unpacks a 1-item tuple.
            (rx_crc,) = struct.unpack_from("<I", self.buf, 2 + HEADER_LEN + length)
            # CRC mismatch = the frame was damaged on the wire. Same recovery as
            # above: skip 2 bytes and resync. The frame is simply lost here; the
            # sender notices (timeout) or the board replies NACK 1, and it resends.
            if crc32(body) != rx_crc:
                self.bad_frames += 1
                del self.buf[:2]
                continue
            # A good frame: keep it, then remove its bytes from the buffer.
            packets.append(Packet(ptype, seq, body[HEADER_LEN:]))
            del self.buf[:total]
        # May be empty, one packet or several.
        return packets


# decode_stats(payload) -> dict. Turns the 52 bytes of a STATS_RSP into
# {"frames_ok": 5, "crc_errors": 0, ...} using the names in STATS_FIELDS.
def decode_stats(payload):
    """STATS_RSP payload (52 bytes) -> dict with the PROTOCOL.md names."""
    if len(payload) != 4 * len(STATS_FIELDS):
        raise ValueError("STATS_RSP must be 52 bytes, got %d" % len(payload))
    # "<13I" = 13 unsigned 32-bit numbers, little-endian.
    values = struct.unpack("<13I", payload)
    return dict(zip(STATS_FIELDS, values))


# diff_stats(before, after) -> dict. Used after a transfer to show only
# what THIS transfer caused. Cumulative counters become after - before;
# per-file counters (cleared by RESET) are shown as they are.
def diff_stats(before, after):
    """Cumulative counters as after - before; per-file values as absolute."""
    result = {}
    for name in STATS_FIELDS:
        if name in PER_FILE_FIELDS:
            result[name] = after[name]
        else:
            # & 0xFFFFFFFF wraps like a 32-bit counter, so even a counter roll-over gives the right difference.
            result[name] = (after[name] - before[name]) & 0xFFFFFFFF
    return result


# FILE_START payload = the file size as one 4-byte number.
def file_start_payload(size):
    return struct.pack("<I", size)


# READ_REQ payload = offset (where to start) and count (how many bytes), two 2-byte numbers.
def read_req_payload(offset, count):
    return struct.pack("<HH", offset, count)


# READ_RSP payload = a 2-byte offset followed by the data bytes. Returns (offset, data).
def decode_read_rsp(payload):
    """READ_RSP payload -> (offset, data)."""
    (offset,) = struct.unpack_from("<H", payload, 0)
    return offset, bytes(payload[2:])
