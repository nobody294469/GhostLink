# =====================================================================
# gl_faults.py  -  deliberately breaks the link to prove recovery works
# =====================================================================
# WHAT THIS FILE DOES
#   FaultyLink is a GhostLinkPC (gl_sender.py) that can inject five kinds
#   of faults on the PC side. The demo then shows that the protocol
#   (CRC check, ACK/NACK, resend, duplicate detection) repairs them.
#   The PC never invents a reply from the board. It only damages what it
#   SENDS or ignores what it RECEIVES.
#
# HOW IT FITS IN THE PROJECT
#   PC app -> USB -> ST-LINK -> UART -> STM32 board.
#   FaultyLink sits at the very start of that chain, so the board sees
#   the faults exactly like real wire problems.
#
# FILES IT USES
#   gl_sender (parent class). Used by: ghostlink_app (fault checkboxes
#   and demo), hw_test, led_probe and test_offline.
# =====================================================================
"""FaultyLink: GhostLinkPC plus PC-side fault injection.

Every fault is applied on the FIRST attempt only of the chosen chunk indexes
(0-based, counted since reset()), so the retry is real recovery. The PC never
fakes a reply: it only damages what it sends or ignores what it receives.
"""
# time.sleep() is used for the pause of the interruption fault.
import time

# The normal sender. FaultyLink extends it (inheritance) and overrides two hooks.
from gl_sender import GhostLinkPC

# The five faults:
#   corruption   = flip a byte AFTER the CRC was made -> board: CRC error, NACK 1
#   loss         = do not send the frame at all -> no answer -> timeout, resend
#   duplicate    = send the same frame twice -> board must not store it twice
#   ack_loss     = ignore the board's real ACK -> timeout, resend -> duplicate
#   interruption = close the port for a while (like pulling the USB cable)
FAULTS = ["corruption", "loss", "duplicate", "ack_loss", "interruption"]

# How many seconds the port stays closed during the interruption fault.
INTERRUPT_PAUSE = 1.5


# FaultyLink = GhostLinkPC + fault injection.
# IMPORTANT: every fault is applied on the FIRST attempt only of the
# chosen chunk numbers. The resend (attempt 1) is clean, so the transfer
# really recovers. If the resends were broken too, we would only prove
# that it fails after 6 attempts, not that recovery works.
# Chunk numbers are 0-based and counted from reset().
class FaultyLink(GhostLinkPC):
    # faults = which chunks get which fault, e.g. {"corruption": {3}, "loss": {7}}.
    # "injected" counts how many times each fault was really applied; the GUI
    # and run_checked_transfer() use it to check the board noticed them all.
    def __init__(self, port, baud=115200, faults=None, serial_factory=None, log=None):
        super().__init__(port, baud, serial_factory=serial_factory, log=log)
        # faults: {"corruption": {3}, "loss": {7}, ...}
        # Start with no chunks for every fault.
        self.faults = {name: set() for name in FAULTS}
        for name, chunks in (faults or {}).items():
            # Refuse a misspelled fault name early.
            if name not in self.faults:
                raise ValueError("unknown fault %r" % name)
            self.faults[name] = set(chunks)
        self.injected = {name: 0 for name in FAULTS}

    # True when fault `name` must be applied right now: only on the first
    # attempt (0) of a chunk whose index is in that fault's set.
    def _active(self, name):
        return self.attempt == 0 and self.chunk_index in self.faults[name]

    # Replaces GhostLinkPC._write. Every DATA frame goes through here, so this
    # is where loss, corruption, duplication and interruption happen.
    def _write(self, frame):
        # LOSS: write nothing. The board never sees the frame; we get a timeout and resend.
        if self._active("loss"):
            self.injected["loss"] += 1
            self.log("FAULT loss: chunk %d not written" % self.chunk_index)
            return
        # CORRUPTION: send a damaged copy instead of the real frame.
        if self._active("corruption"):
            damaged = bytearray(frame)
            # Index 8 = the first payload byte (2 marker + 6 header bytes before it).
            # A frame with no payload is only 12 bytes long, so then we flip byte 3
            # (the TYPE) instead. XOR 0xFF flips all 8 bits. The CRC was calculated
            # BEFORE this change, so the board's CRC check fails -> NACK 1.
            damaged[8 if len(frame) > 12 else 3] ^= 0xFF    # first payload byte
            self.injected["corruption"] += 1
            self.log("FAULT corruption: chunk %d byte flipped after CRC" % self.chunk_index)
            # super()._write = the normal write of the parent class GhostLinkPC.
            super()._write(bytes(damaged))
            return
        # Normal send of the good frame.
        super()._write(frame)
        # DUPLICATE: send the same good frame a second time. The board ACKs it but must not store it twice.
        if self._active("duplicate"):
            self.injected["duplicate"] += 1
            self.log("FAULT duplicate: chunk %d written twice" % self.chunk_index)
            super()._write(frame)
        # INTERRUPTION: the frame was sent, now we close the port for 1.5 s, like
        # pulling the USB cable. The ACK of the board is lost or discarded, so we
        # time out, resend, and the board sees a duplicate it must not store twice.
        if self._active("interruption"):
            self.injected["interruption"] += 1
            self.log("FAULT interruption: closing port for %.1f s" % INTERRUPT_PAUSE)
            # Close the port (the cable is 'pulled').
            self.ser.close()
            time.sleep(INTERRUPT_PAUSE)
            # Open the same port again (the cable is 'plugged in').
            self.ser.open()
            # Throw away anything left in the port's input/output buffers.
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()
            # A brand-new empty StreamParser: forget any half-received frame.
            self.parser = type(self.parser)()
            self.rx_queue.clear()
            self.log("FAULT interruption: port reopened, buffers flushed")

    # ACK-LOSS: ignore the real ACK on the first attempt. Returning False
    # makes send_data() keep waiting until timeout and then resend.
    def _accept_ack(self, pkt):
        if self._active("ack_loss"):
            self.injected["ack_loss"] += 1
            self.log("FAULT ack_loss: ignoring real ACK seq %d" % pkt.seq)
            return False
        return True
