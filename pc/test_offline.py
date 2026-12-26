# =====================================================================
# test_offline.py  -  21 checks that need NO hardware
# =====================================================================
# WHAT THIS FILE DOES
#   A fake board (FakeBoard) and a fake serial port (FakeSerial) live in
#   memory and follow the same rules as the real firmware. The real PC
#   code (gl_protocol, gl_sender, gl_faults, gl_file) is connected to them,
#   so file transfer, all five faults and the NACK cases can be tested
#   anywhere, in a few seconds. Run:  python test_offline.py
#   Expected last line: 21/21 checks passed.
#
# HOW IT FITS IN THE PROJECT
#   Real chain: PC app -> USB -> ST-LINK -> UART -> STM32 board.
#   Here the whole chain after the PC code is replaced by FakeSerial +
#   FakeBoard. hw_test.py repeats the main checks on the real board.
#
# FILES IT USES
#   gl_protocol, gl_faults, gl_file, gl_sender (the code under test).
# =====================================================================
"""Offline tests (no hardware). A fake in-memory serial port emulates the
firmware rules from docs/PROTOCOL.md, so send_file and all five faults can be
exercised end to end.

Run:  python -I test_offline.py   (or: python test_offline.py)
"""
import os
import struct
import sys
import threading
import zlib

# Put this script's own folder first on the import path. Then
# "import gl_protocol" works wherever the script is started from, also
# with python -I (isolated mode does not add the script folder itself).
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import gl_protocol as gp
import gl_faults
from gl_faults import FaultyLink
from gl_file import run_checked_transfer, send_file, test_data, read_back, start_file
from gl_sender import GhostLinkPC, SendFailed

# Overrides the 1.5 s pause of the interruption fault with 0.3 s (the real value is only needed on hardware).
gl_faults.INTERRUPT_PAUSE = 0.3      # keep the offline run quick


# FakeBoard = a software copy of the firmware's behaviour: it receives
# frames byte by byte, checks them like the real board and answers ACK,
# NACK, STATS or READ replies. It also keeps the same 13 counters.
class FakeBoard:
    """Firmware emulation: byte state machine + frame handling + counters."""

    # self.out = bytes the board has 'sent' to the PC. state/body/need = the byte-by-byte frame receiver.
    def __init__(self):
        self.stats = {name: 0 for name in gp.STATS_FIELDS}
        self.out = bytearray()
        self.state = 0
        self.body = bytearray()
        self.need = 0
        self.lock = threading.Lock()
        self.session_reset()
        # Like the real board, it prints a text banner at start-up. The PC parser must skip it.
        self.out += b"GHOSTLINK READY\r\n"

    # What RESET does on the board: forget the sequence state and the file, and clear the three per-file counters.
    def session_reset(self):
        self.expected = 0
        self.last = None
        self.file_size = 0
        self.file_active = False
        self.file_buf = bytearray()
        self.stats["stored_chunks"] = 0
        self.stats["stored_bytes"] = 0
        self.stats["data_crc"] = 0

    # Counts the ACK/NACK and puts the encoded reply frame into the output buffer.
    def reply(self, ptype, seq, payload=b""):
        if ptype == gp.ACK:
            self.stats["acks_sent"] += 1
        if ptype == gp.NACK:
            self.stats["nacks_sent"] += 1
        self.out += gp.encode(ptype, seq, payload)

    # The board's receiver as a small state machine, fed one byte at a time:
    #   state 0 = looking for A5
    #   state 1 = got A5, expecting 5A
    #   state 2 = collecting header, payload and CRC
    # When the whole frame is there, frame_done() handles it.
    def on_byte(self, b):
        if self.state == 0:
            if b == 0xA5:
                self.state = 1
        elif self.state == 1:
            if b == 0x5A:
                self.state = 2
                self.body = bytearray()
                self.need = gp.HEADER_LEN
            elif b != 0xA5:
                self.state = 0
        else:
            self.body.append(b)
            if len(self.body) == gp.HEADER_LEN:
                ver, _, _, length = struct.unpack_from("<BBHH", self.body)
                # Bad version or too long: count an invalid packet and go back to hunting for A5.
                if ver != 1 or length > 64:
                    self.stats["invalid_packets"] += 1
                    self.state = 0
                    return
                self.need = gp.HEADER_LEN + length + 4
            if len(self.body) == self.need:
                self.state = 0
                self.frame_done(bytes(self.body))

    # Handles one complete frame the same way the firmware does.
    def frame_done(self, body):
        _, ptype, seq, length = struct.unpack_from("<BBHH", body)
        data = body[:gp.HEADER_LEN + length]
        (rx_crc,) = struct.unpack_from("<I", body, gp.HEADER_LEN + length)
        # CRC mismatch: count it and answer NACK 1 (the SEQ is only echoed, it is not trusted).
        if gp.crc32(data) != rx_crc:
            self.stats["crc_errors"] += 1
            self.reply(gp.NACK, seq, b"\x01")
            return
        self.stats["frames_ok"] += 1
        payload = data[gp.HEADER_LEN:]
        # A DATA chunk: three cases follow, depending on its SEQ.
        if ptype == gp.DATA:
            if length == 0:
                self.reply(gp.NACK, seq, b"\x08")
                return
            # The right chunk: store it and ACK.
            if seq == self.expected:
                if self.file_active and len(self.file_buf) + len(payload) > self.file_size:
                    self.reply(gp.NACK, seq, b"\x07")
                    return
                if self.file_active:
                    self.file_buf += payload
                self.stats["stored_chunks"] += 1
                self.stats["stored_bytes"] += len(payload)
                # running CRC32 over all accepted payload bytes
                # Running CRC32 over all stored payload bytes (the previous value is the start value).
                self.stats["data_crc"] = zlib.crc32(payload, self.stats["data_crc"]) & 0xFFFFFFFF
                self.last = seq
                self.expected = (seq + 1) & 0xFFFF
                self.reply(gp.ACK, seq)
            # Same SEQ as the last stored chunk = a duplicate (resend or repeated frame): ACK again, do NOT store it twice.
            elif seq == self.last:
                self.stats["duplicates"] += 1
                self.reply(gp.ACK, seq)
            else:
                self.stats["seq_errors"] += 1
                # Any other SEQ: wrong sequence, NACK 6.
                self.reply(gp.NACK, seq, b"\x06")
        # RESET: new session, ACK.
        elif ptype == gp.RESET:
            self.session_reset()
            self.reply(gp.ACK, seq)
        # FILE_START: the payload must be 4 bytes. Size above 16384 gives NACK 7, size 0 or a bad length gives NACK 8.
        elif ptype == gp.FILE_START:
            if len(payload) != 4:
                self.reply(gp.NACK, seq, b"\x08")
                return
            (size,) = struct.unpack("<I", payload)
            if size > gp.MAX_FILE_SIZE:
                self.reply(gp.NACK, seq, b"\x07")
            elif size == 0:
                self.reply(gp.NACK, seq, b"\x08")
            else:
                self.session_reset()
                self.file_size = size
                self.file_active = True
                self.reply(gp.ACK, seq)
        # READ_REQ: refuse (NACK 8) when count is 0 or above 60, or the range is not inside what is stored. Otherwise answer READ_RSP.
        elif ptype == gp.READ_REQ:
            offset, count = struct.unpack("<HH", payload[:4])
            if count == 0 or count > 60 or offset + count > self.stats["stored_bytes"] \
                    or offset + count > len(self.file_buf):
                self.reply(gp.NACK, seq, b"\x08")
            else:
                self.reply(gp.READ_RSP, seq,
                           struct.pack("<H", offset) + bytes(self.file_buf[offset:offset + count]))
        # STATS_REQ: send the 13 counters in the fixed order of STATS_FIELDS.
        elif ptype == gp.STATS_REQ:
            self.out += gp.encode(gp.STATS_RSP, seq,
                                  struct.pack("<13I", *[self.stats[n] for n in gp.STATS_FIELDS]))
        else:
            # Any other type: unknown type, NACK 4.
            self.stats["invalid_packets"] += 1
            self.reply(gp.NACK, seq, b"\x04")


# FakeSerial has the same methods as pyserial's Serial (write, read, in_waiting, close, open...) but is wired to a FakeBoard.
class FakeSerial:
    """Minimal pyserial look-alike connected to a FakeBoard."""

    def __init__(self, board):
        self.board = board
        self.is_open = True

    # Writing to the port = handing the bytes to the board. A closed port raises an error, like a real one.
    def write(self, data):
        if not self.is_open:
            raise IOError("port closed")
        for b in data:
            self.board.on_byte(b)
        return len(data)

    def flush(self):
        pass

    @property
    # How many bytes the board has ready to read.
    def in_waiting(self):
        if not self.is_open:
            raise IOError("port closed")
        return len(self.board.out)

    # Return up to n bytes. If nothing is there, wait 5 ms like a real read with a short timeout.
    def read(self, n=1):
        if not self.is_open:
            raise IOError("port closed")
        if not self.board.out:
            threading.Event().wait(0.005)
            return b""
        data = bytes(self.board.out[:n])
        del self.board.out[:n]
        return data

    def close(self):
        self.is_open = False

    def open(self):
        self.is_open = True

    def reset_input_buffer(self):
        self.board.out.clear()

    def reset_output_buffer(self):
        pass


# Returns a function that makes a FakeSerial. It is passed to GhostLinkPC as serial_factory.
def make_factory(board):
    return lambda port, baud: FakeSerial(board)


# Below: the tests. Each check() adds True/False to `results` and prints PASS/FAIL.
# ------------------------------------------------------------------ tests
results = []


def check(name, ok, detail=""):
    results.append(ok)
    print("%s  %s %s" % ("PASS" if ok else "FAIL", name, detail))


# The standard CRC32 check value for the text 123456789.
def test_crc():
    check("crc32('123456789') == 0xCBF43926", gp.crc32(b"123456789") == 0xCBF43926)


# The frame for DATA, SEQ 0, payload "Hi" must start with A5 5A 01 01 0000 0200 4869 (little-endian numbers; 4869 = the letters Hi).
def test_example_frame():
    f = gp.encode(gp.DATA, 0, b"Hi")
    check("example frame header", f[:10] == bytes.fromhex("A55A0101000002004869"))


# encode() then StreamParser must give the same packet back.
def test_round_trip():
    frame = gp.encode(gp.DATA, 1234, b"hello")
    pkts = gp.StreamParser().feed(frame)
    ok = len(pkts) == 1 and pkts[0].ptype == gp.DATA and pkts[0].seq == 1234 \
        and pkts[0].payload == b"hello"
    check("encode/parse round trip", ok)


# The parser must cope with a frame arriving one byte at a time, and with two frames arriving together.
def test_split_and_concat():
    p = gp.StreamParser()
    frame = gp.encode(gp.ACK, 7)
    got = []
    for b in frame:
        got += p.feed(bytes([b]))
    check("split packet (byte by byte)", len(got) == 1 and got[0].seq == 7)
    two = gp.encode(gp.DATA, 1, b"a") + gp.encode(gp.DATA, 2, b"bb")
    got = gp.StreamParser().feed(two)
    check("two packets in one read", [x.seq for x in got] == [1, 2])


# The parser must skip the boot banner and a corrupted frame, find the
# next good frame (resync), and also skip a frame whose LEN is impossible
# (255 is more than 64).
def test_resync():
    good = gp.encode(gp.DATA, 5, b"xyz")
    bad = bytearray(gp.encode(gp.DATA, 4, b"abc"))
    # Flip a payload byte so the CRC no longer matches.
    bad[9] ^= 0xFF
    stream = b"GHOSTLINK READY\r\n" + bytes(bad) + b"\x00\xA5" + good
    p = gp.StreamParser()
    got = p.feed(stream)
    check("banner skipped + corrupted frame resync",
          len(got) == 1 and got[0].seq == 5 and p.bad_frames >= 1)
    bad_len = bytes.fromhex("A55A01010000FF00") + good
    got = gp.StreamParser().feed(bad_len)
    check("bad LEN frame resync", len(got) == 1 and got[0].seq == 5)


# STATS bytes 0..12 must be decoded into the right named fields.
def test_stats_decode():
    payload = struct.pack("<13I", *range(13))
    s = gp.decode_stats(payload)
    check("decode_stats order", s["frames_ok"] == 0 and s["data_crc"] == 10
          and s["uart_overruns"] == 12)


# 63 chunks = 4000 bytes in 64-byte pieces (62 full + 1 of 32 bytes). No faults, so no resends.
def test_clean_transfer():
    board = FakeBoard()
    link = GhostLinkPC("FAKE", serial_factory=make_factory(board))
    data = test_data(4000)
    r = run_checked_transfer(link, data)
    check("clean 4000-byte transfer", r["passed"] and r["chunks"] == 63,
          "chunks=%d sha=%s" % (r["chunks"], "MATCH" if r["match"] else "MISMATCH"))
    check("clean: no retransmissions", link.counters["retransmissions"] == 0)


# One fault at chunks 3 and 7: the transfer must still pass, 2 injections, and the counters must show the expected recovery.
def test_fault(name, expect):
    board = FakeBoard()
    link = FaultyLink("FAKE", faults={name: {3, 7}}, serial_factory=make_factory(board))
    r = run_checked_transfer(link, test_data(2000))
    ok = r["passed"] and link.injected[name] == 2 and expect(link, r["diff"])
    check("fault %-12s" % name, ok,
          "injected=%d retrans=%d timeouts=%d dup=%d crc=%d"
          % (link.injected[name], link.counters["retransmissions"],
             link.counters["timeouts"], r["diff"]["duplicates"], r["diff"]["crc_errors"]))


# All five faults in one transfer (at different chunks): it must still pass.
def test_all_faults():
    board = FakeBoard()
    faults = {"corruption": {3}, "loss": {7}, "duplicate": {10},
              "ack_loss": {12}, "interruption": {15}}
    link = FaultyLink("FAKE", faults=faults, serial_factory=make_factory(board))
    r = run_checked_transfer(link, test_data(2000))
    check("all five faults together", r["passed"] and all(v == 1 for v in link.injected.values()),
          str(link.injected))


# The board's refusals: NACK 7 (too big), NACK 8 (bad read), NACK 6 (wrong sequence), and send_data() must raise SendFailed on NACK 6.
def test_rejections():
    board = FakeBoard()
    link = GhostLinkPC("FAKE", serial_factory=make_factory(board))
    link.reset()
    try:
        start_file(link, 20000)
        check("oversize FILE_START -> NACK 7", False)
    except SendFailed as e:
        check("oversize FILE_START -> NACK 7", e.reason == 7)
    pkt = link.request(gp.READ_REQ, gp.read_req_payload(0, 10))
    check("bad READ_REQ -> NACK 8", pkt.ptype == gp.NACK and pkt.nack_reason == 8)
    pkt = link.exchange(gp.DATA, 0, b"", (gp.ACK,))
    check("0-length DATA -> NACK 8", pkt.ptype == gp.NACK and pkt.nack_reason == 8)
    link.reset()
    link.send_data(b"first")
    pkt = link.exchange(gp.DATA, 5, b"x", (gp.ACK,))
    check("out-of-order seq -> NACK 6", pkt.ptype == gp.NACK and pkt.nack_reason == 6)
    try:
        # Force a wrong SEQ so the board answers NACK 6.
        link.seq = 9
        link.send_data(b"y")
        check("send_data on NACK 6 raises SendFailed", False)
    except SendFailed as e:
        check("send_data on NACK 6 raises SendFailed", e.reason == 6)


# If no frame ever reaches the board, send_data() must try 6 times (6 timeouts) and then raise SendFailed.
def test_dead_link():
    board = FakeBoard()
    link = GhostLinkPC("FAKE", serial_factory=make_factory(board))
    link.reset()
    # Replace the write method with one that does nothing.
    link._write = lambda frame: None          # nothing ever reaches the board
    try:
        link.send_data(b"z")
        check("dead link -> SendFailed after 6 attempts", False)
    except SendFailed:
        check("dead link -> SendFailed after 6 attempts",
              link.counters["sent"] == 6 and link.counters["timeouts"] == 6)


# Runs all tests and prints the total. Exit code 0 means everything passed.
def main():
    test_crc()
    test_example_frame()
    test_round_trip()
    test_split_and_concat()
    test_resync()
    test_stats_decode()
    test_clean_transfer()
    # Corruption: 2 CRC errors on the board and 2 CRC NACKs seen by the PC.
    test_fault("corruption", lambda l, d: d["crc_errors"] == 2 and l.counters["crc_nacks"] == 2)
    # Loss: 2 timeouts and no CRC error (the frame never arrived).
    test_fault("loss", lambda l, d: l.counters["timeouts"] == 2 and d["crc_errors"] == 0)
    # Duplicate: the board counts 2 duplicates, and the PC needs no resend.
    test_fault("duplicate", lambda l, d: d["duplicates"] == 2 and l.counters["retransmissions"] == 0)
    # ACK loss: 2 ignored ACKs and 2 duplicates (the resend reaches the board a second time).
    test_fault("ack_loss", lambda l, d: d["duplicates"] == 2 and l.counters["ignored_acks"] == 2)
    # Interruption: 2 timeouts and 2 duplicates.
    test_fault("interruption", lambda l, d: l.counters["timeouts"] == 2 and d["duplicates"] == 2)
    test_all_faults()
    test_rejections()
    test_dead_link()
    passed = sum(results)
    print("\n%d/%d checks passed" % (passed, len(results)))
    return 0 if passed == len(results) else 1


if __name__ == "__main__":
    sys.exit(main())
