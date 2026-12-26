# =====================================================================
# gl_sender.py  -  sends frames to the board and makes delivery reliable
# =====================================================================
# WHAT THIS FILE DOES
#   Class GhostLinkPC owns the serial port and implements
#   "Stop-and-Wait ARQ":
#     - send ONE frame, then wait for the board's answer before the next
#     - ACK with the right SEQ        -> good, go on
#     - CRC NACK or no answer at all  -> send the same frame again
#     - any other NACK                -> give up (SendFailed)
#   ARQ = Automatic Repeat reQuest: the sender repeats a frame by itself
#   when it was not confirmed. This is how we get a reliable transfer
#   over a link that can corrupt or lose frames.
#
# HOW IT FITS IN THE PROJECT
#   PC app -> USB -> ST-LINK -> UART -> STM32 board.
#   This file is the PC end of that chain: it writes frames to the COM
#   port and reads the replies back.
#
# FILES IT USES
#   gl_protocol (frame format, encode, StreamParser).
#   Used by: gl_faults (subclass that injects faults), gl_file (file
#   transfer), ghostlink_app, hw_test, led_probe and test_offline.
# =====================================================================
"""GhostLinkPC: Stop-and-Wait ARQ sender over a serial port.

Rules (PROTOCOL.md, "PC sender rules"):
  - timeout 0.3 s, max 6 attempts (1 + 5 retries)
  - ACK with the right seq            -> success
  - NACK reason 1 (CRC, any seq)      -> retransmit
  - any other NACK                    -> SendFailed immediately
  - all attempts used up              -> SendFailed
"""
# time.monotonic() = a clock that only moves forward (not changed by the
# user or by clock updates). Perfect for measuring timeouts.
import time

# gp = our protocol file: frame format, type codes, encode(), StreamParser.
import gl_protocol as gp

# How long we wait for an answer to ONE attempt: 0.3 seconds.
# A normal reply comes back within a few milliseconds (a full 64-byte
# frame needs only about 7 ms on the wire at 115200 baud). So 0.3 s is
# much longer than a normal answer, but still short enough that a lost
# frame is repaired quickly and the transfer does not feel stuck.
ACK_TIMEOUT = 0.3
# Maximum tries per frame = 1 first try + 5 retries. Enough to survive
# a few unlucky losses, but not endless: if the board still does not
# answer, we stop and report an explicit failure (SendFailed) instead of
# hanging forever or pretending it worked.
MAX_ATTEMPTS = 6


# SendFailed = the error we raise when a frame could NOT be delivered.
# "reason" holds the NACK code if the board refused it, or None if the
# board simply never answered.
class SendFailed(Exception):
    """Raised when a frame could not be delivered (explicit failure)."""

    def __init__(self, message, reason=None):
        super().__init__(message)
        self.reason = reason      # NACK reason code, or None for "no answer"


# Opens the real COM port with pyserial. The import is inside the function
# so it only happens when a real port is opened (offline tests use a fake
# port and do not need pyserial at all).
#   timeout=0.02       : read() returns after at most 20 ms, so our wait
#                        loops stay responsive.
#   write_timeout=1.0  : a write that cannot finish in 1 s raises an error
#                        instead of hanging the program.
# Default serial format is 8N1, as the board expects.
def open_serial(port, baud):
    import serial                 # pyserial
    return serial.Serial(port, baud, timeout=0.02, write_timeout=1.0)


# GhostLinkPC = the PC side of the link. Normal use:
#     link = GhostLinkPC("COM10")
#     link.reset()               # new session on the board
#     link.send_data(chunk)      # reliable, one chunk at a time
#     link.get_stats()           # read the board's counters
# The methods _write and _accept_ack are "hooks": the subclass FaultyLink
# (gl_faults.py) overrides them to inject faults.
class GhostLinkPC:
    # Inputs : port name (e.g. "COM10"), baud rate, optional serial_factory
    #          (tests pass a fake port here), optional log function.
    # It opens the port and sets up the parser and the counters.
    def __init__(self, port, baud=115200, serial_factory=None, log=None):
        self.port = port
        self.baud = baud
        # Use the fake port factory if one was given, otherwise open the real port.
        factory = serial_factory or open_serial
        # self.ser = the open serial port object.
        self.ser = factory(port, baud)
        # Cuts the incoming byte stream into packets.
        self.parser = gp.StreamParser()
        self.rx_queue = []            # parsed packets not yet consumed
        # If no log function was given, use one that does nothing.
        self.log = log or (lambda text: None)
        # Next DATA sequence number. It goes up by one for every chunk the board
        # acknowledges and wraps at 65536 (16 bits).
        self.seq = 0                  # next DATA seq (u16)
        self.ctrl_seq = 0             # seq used for control frames (just echoed)
        self.chunk_index = 0          # DATA chunks sent since reset()
        self.attempt = 0              # attempt number of the current send (0 = first)
        self.counters = self.new_counters()

    # Returns a fresh dictionary of statistics (shown in the "PC side" box of
    # the GUI). @staticmethod = it does not need "self".
    @staticmethod
    def new_counters():
        return {
            "sent": 0,                # DATA frames written (incl. retransmissions)
            "chunks_ok": 0,           # DATA chunks acknowledged
            "retransmissions": 0,
            "timeouts": 0,
            "acks_received": 0,
            "nacks_received": 0,
            "crc_nacks": 0,
            "ignored_acks": 0,        # real ACKs deliberately ignored (ACK-loss fault)
            "stale_replies": 0,       # replies with a seq we are not waiting for
            "send_failed": 0,
        }

    # ---------------- low level I/O (hooks for FaultyLink) ----------------
    # Closes the port. Errors are ignored because it may already be closed.
    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass

    # The ONE place where frames leave the PC. flush() pushes the bytes out
    # now instead of keeping them in a buffer. FaultyLink overrides this
    # method to damage, drop or repeat frames.
    def _write(self, frame):
        """Put bytes on the wire. FaultyLink overrides this."""
        self.ser.write(frame)
        self.ser.flush()

    # Hook: return False to pretend a real ACK did not arrive (the ACK-loss
    # fault). The normal link always accepts it.
    def _accept_ack(self, pkt):
        """Return False to ignore a real ACK. FaultyLink overrides this."""
        return True

    # Reads whatever the port has right now and feeds it to the parser.
    # Complete packets are added to rx_queue. Called again and again while
    # we wait for a reply.
    def _poll(self):
        """Read whatever is available and parse it into rx_queue."""
        try:
            # in_waiting = how many bytes are already received. Read them all at once.
            # If there are none, read(1) waits up to 20 ms for one byte, so the loop
            # does not burn the CPU.
            waiting = self.ser.in_waiting
            data = self.ser.read(waiting if waiting > 0 else 1)
        except Exception:
            # port may be closed during an interruption fault
            # Short pause so a closed port does not make this loop spin at full speed.
            time.sleep(0.01)
            return
        # The parser returns the complete packets it could cut out (maybe none yet).
        if data:
            self.rx_queue.extend(self.parser.feed(data))

    # _wait_reply(seq, types, deadline) -> Packet or None.
    # Waits until `deadline` for a packet of one of the wanted types with the
    # wanted seq, or for a CRC NACK. Returns None if the time ran out.
    def _wait_reply(self, seq, types, deadline):
        """Wait for a packet of one of `types` with this seq, or a CRC NACK.

        Returns the packet, or None on timeout. Other packets are counted as
        stale and dropped (e.g. the second ACK caused by a duplicate frame).
        """
        while time.monotonic() < deadline:
            # First use packets that are already received; when the queue is empty, read the port again.
            while self.rx_queue:
                pkt = self.rx_queue.pop(0)
                # A CRC NACK is accepted whatever its SEQ says. When the board sees a
                # damaged frame it cannot trust the SEQ it read from it, so the SEQ in
                # this NACK may be wrong. We only need to know "resend".
                if pkt.ptype == gp.NACK and pkt.nack_reason == gp.NACK_CRC:
                    return pkt                # seq untrusted for reason 1
                if pkt.seq == seq and pkt.ptype in types:
                    return pkt
                # An answer we were not waiting for (for example the second ACK of a duplicated frame): count it and drop it.
                self.counters["stale_replies"] += 1
                self.log("ignored stale reply: %s" % pkt)
            self._poll()
        # The deadline passed with no usable reply.
        return None

    # Reads and throws away everything that arrives for a short time. Used
    # by reset() so old leftovers (boot banner, late ACKs) cannot be mistaken
    # for answers to the new request.
    def drain(self, duration=0.05):
        """Read and discard input for a short time."""
        end = time.monotonic() + duration
        while time.monotonic() < end:
            self._poll()
        self.rx_queue.clear()

    # ---------------- DATA with Stop-and-Wait ----------------
    # send_data(payload) -> number of attempts used.
    # Sends ONE DATA chunk reliably (Stop-and-Wait ARQ). Called once per
    # 64-byte chunk by gl_file.send_file(). Raises SendFailed if the chunk
    # could not be delivered.
    def send_data(self, payload):
        """Send one DATA chunk reliably. Returns the number of attempts used."""
        # The SEQ of this chunk. It stays the same on every retry, so the board can recognise a repeated chunk.
        seq = self.seq
        # Build the frame once; every retry sends exactly the same bytes.
        frame = gp.encode(gp.DATA, seq, payload)
        try:
            # Up to 6 tries: attempt 0 is the first send, 1..5 are resends.
            for attempt in range(MAX_ATTEMPTS):
                # Remember the attempt number: FaultyLink uses it to damage only attempt 0.
                self.attempt = attempt
                if attempt > 0:
                    self.counters["retransmissions"] += 1
                    self.log("chunk %d seq %d: retransmit (attempt %d)"
                             % (self.chunk_index, seq, attempt + 1))
                self.counters["sent"] += 1
                # Send the frame (FaultyLink may drop, damage or repeat it here).
                self._write(frame)
                # We will wait for the answer until this moment (0.3 s from now).
                deadline = time.monotonic() + ACK_TIMEOUT
                # Inner loop: lets us ignore an ACK (ACK-loss fault) and keep waiting until the deadline.
                while True:
                    # Wait for an ACK or NACK that carries our SEQ (CRC NACKs are returned too).
                    pkt = self._wait_reply(seq, (gp.ACK, gp.NACK), deadline)
                    # Silence for 0.3 s: the frame or its answer was lost. Count it and leave the inner loop to resend.
                    if pkt is None:
                        self.counters["timeouts"] += 1
                        self.log("chunk %d seq %d: timeout" % (self.chunk_index, seq))
                        break                                  # retransmit
                    if pkt.ptype == gp.ACK:
                        self.counters["acks_received"] += 1
                        # ACK-loss fault: pretend this ACK never arrived. We keep waiting until
                        # the deadline passes (a timeout) and then resend. The board then sees
                        # the same chunk twice (a duplicate) and ACKs it without storing it again.
                        if not self._accept_ack(pkt):
                            self.counters["ignored_acks"] += 1
                            continue                           # keep waiting -> timeout
                        self.counters["chunks_ok"] += 1
                        # Success: the next chunk gets the next SEQ (16 bits, wraps to 0 after 65535).
                        self.seq = (self.seq + 1) & 0xFFFF
                        return attempt + 1
                    # NACK
                    # Anything left here is a NACK. Its reason code decides what we do.
                    self.counters["nacks_received"] += 1
                    reason = pkt.nack_reason
                    # NACK 1 = the board saw a damaged frame. The same frame will most
                    # probably get through next time, so we retry.
                    if reason == gp.NACK_CRC:
                        self.counters["crc_nacks"] += 1
                        self.log("chunk %d seq %d: NACK 1 (CRC)" % (self.chunk_index, seq))
                        break                                  # retransmit
                    # Any OTHER NACK (4 unknown type, 6 wrong sequence, 7 too big, 8 bad
                    # range) means the frame arrived intact but the board will not accept it.
                    # Sending the identical frame again would give the same answer, so we
                    # fail at once with the reason.
                    self.counters["send_failed"] += 1
                    raise SendFailed("seq %d rejected: NACK %s (%s)"
                                     % (seq, reason, gp.NACK_NAMES.get(reason, "?")), reason)
            # All 6 attempts used and no ACK: give up with an explicit error.
            self.counters["send_failed"] += 1
            raise SendFailed("seq %d: no ACK after %d attempts" % (seq, MAX_ATTEMPTS))
        # Runs on success AND on failure: count every chunk so the 0-based chunk index (used by the fault injection) stays correct.
        finally:
            self.chunk_index += 1

    # ---------------- control frames ----------------
    # exchange(ptype, seq, payload, reply_types) -> Packet.
    # Sends a CONTROL frame (not DATA) with a chosen SEQ and waits for the
    # reply. Retries on timeout or CRC NACK (max 6 attempts). Other NACKs
    # are returned to the caller, who decides what to do (tests and the LED
    # buttons want to see them). Raises SendFailed if nothing came back.
    def exchange(self, ptype, seq, payload, reply_types):
        """Send a frame with an explicit seq and wait for its reply.

        Retries on timeout or CRC NACK (up to 6 attempts). Returns the reply
        packet, which may be a NACK; raises SendFailed if nothing came back.
        """
        frame = gp.encode(ptype, seq, payload)
        for attempt in range(MAX_ATTEMPTS):
            # Written directly (not through _write) so faults are never applied to control frames.
            self.ser.write(frame)
            self.ser.flush()
            # Accept the expected reply type or a NACK.
            pkt = self._wait_reply(seq, tuple(reply_types) + (gp.NACK,),
                                   time.monotonic() + ACK_TIMEOUT)
            # Timeout: try again.
            if pkt is None:
                continue
            # CRC NACK: the frame was damaged on the way, so send it again.
            if pkt.ptype == gp.NACK and pkt.nack_reason == gp.NACK_CRC:
                continue
            return pkt
        # All attempts used without a reply.
        raise SendFailed("%s: no reply after %d attempts"
                         % (gp.TYPE_NAMES.get(ptype, ptype), MAX_ATTEMPTS))

    # request(ptype, payload) -> Packet.
    # Easy way to send STATS_REQ, RESET, FILE_START or READ_REQ. It chooses
    # the expected reply type and the SEQ for you and calls exchange().
    def request(self, ptype, payload=b""):
        """Send a control frame (STATS_REQ, RESET, FILE_START, READ_REQ)."""
        # Which reply type we expect for each request type.
        reply = {gp.STATS_REQ: (gp.STATS_RSP,), gp.RESET: (gp.ACK,),
                 gp.FILE_START: (gp.ACK,), gp.READ_REQ: (gp.READ_RSP,)}
        # Control frames have their own SEQ counter. The board just copies it into its reply so we can match the answer to the question.
        seq = self.ctrl_seq
        self.ctrl_seq = (self.ctrl_seq + 1) & 0xFFFF
        return self.exchange(ptype, seq, payload, reply.get(ptype, (gp.ACK,)))

    # Starts a new session on the board AND on the PC side. Called at the
    # start of every file transfer.
    def reset(self):
        """Start a new session on the board and locally."""
        # Throw away old bytes first.
        self.drain(0.05)
        pkt = self.request(gp.RESET)
        if pkt.ptype != gp.ACK:
            raise SendFailed("RESET refused: %s" % pkt, pkt.nack_reason)
        # After RESET the board expects DATA to start at SEQ 0 again.
        self.seq = 0
        # Fault chunk numbers are counted from the RESET.
        self.chunk_index = 0

    # Asks the board for its 13 counters and returns them as a dict (see gl_protocol.STATS_FIELDS).
    def get_stats(self):
        pkt = self.request(gp.STATS_REQ)
        if pkt.ptype != gp.STATS_RSP:
            raise SendFailed("STATS_REQ refused: %s" % pkt, pkt.nack_reason)
        return gp.decode_stats(pkt.payload)
