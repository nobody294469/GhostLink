# =====================================================================
# gl_file.py  -  sends a whole file and checks that it arrived intact
# =====================================================================
# WHAT THIS FILE DOES
#   1. RESET the board, tell it the file size (FILE_START)
#   2. send the file in 64-byte chunks (each with Stop-and-Wait ARQ)
#   3. ask the board for its STATS counters
#   4. read the file back from the board (READ_REQ, 60 bytes per reply)
#   5. compare SHA-256 fingerprints of the original and the read-back copy
#   run_checked_transfer() adds the demo's pass/fail rules on top.
#
# HOW IT FITS IN THE PROJECT
#   PC app -> USB -> ST-LINK -> UART -> STM32 board.
#   The board keeps the file in a 16 KB buffer; this file proves the
#   board stored every byte exactly once and in the right order.
#
# FILES IT USES
#   gl_protocol (frames, STATS decoding) and gl_sender (SendFailed, link).
#   Used by: ghostlink_app, hw_test, led_probe and test_offline.
# =====================================================================
"""File transfer on top of GhostLinkPC: RESET, FILE_START, 64-byte chunks,
STATS check, READ_REQ readback and SHA-256 comparison (PC side only)."""
# hashlib = gives us SHA-256. A SHA-256 is a fingerprint of data: same data -> same fingerprint; change one bit -> completely different one.
import hashlib
import time

import gl_protocol as gp
from gl_sender import SendFailed

# Each DATA frame carries at most 64 payload bytes, so the file is cut into pieces of 64.
CHUNK_SIZE = 64


# Returns the SHA-256 fingerprint of some bytes as a hex text.
def sha256(data):
    return hashlib.sha256(data).hexdigest()


# Built-in test file of `size` bytes. It is deterministic: the same bytes
# every time, so results can be compared between runs. "& 0xFF" keeps a
# single byte; adding (i >> 8) changes the pattern every 256 bytes so it
# is not just a short repeating pattern.
def test_data(size=2000):
    """Built-in deterministic test data."""
    return bytes((i * 7 + (i >> 8)) & 0xFF for i in range(size))


# Tells the board how big the file will be (FILE_START). The board must
# ACK it. A NACK (e.g. 7 = bigger than 16 KB) raises SendFailed.
def start_file(link, size):
    pkt = link.request(gp.FILE_START, gp.file_start_payload(size))
    if pkt.ptype != gp.ACK:
        raise SendFailed("FILE_START(%d) refused: NACK %s" % (size, pkt.nack_reason),
                         pkt.nack_reason)


# read_back(link, size) -> the bytes stored on the board.
# Asks the board for the file in pieces (READ_REQ), because one reply
# carries at most MAX_READ = 60 data bytes. Each reply is checked: the
# offset and the length must be what we asked for.
def read_back(link, size):
    out = bytearray()
    while len(out) < size:
        # Ask for 60 bytes, or for whatever is left at the end of the file.
        count = min(gp.MAX_READ, size - len(out))
        pkt = link.request(gp.READ_REQ, gp.read_req_payload(len(out), count))
        if pkt.ptype != gp.READ_RSP:
            raise SendFailed("READ_REQ(%d,%d) refused: NACK %s"
                             % (len(out), count, pkt.nack_reason), pkt.nack_reason)
        offset, chunk = gp.decode_read_rsp(pkt.payload)
        # Safety check: the board must answer exactly the part we asked for.
        if offset != len(out) or len(chunk) != count:
            raise SendFailed("bad READ_RSP: offset %d len %d" % (offset, len(chunk)))
        out += chunk
    return bytes(out)


# send_file(link, data, progress_cb=None) -> dict with the results.
# Does steps 1-5 from the header. progress_cb(done, total) is called
# after every chunk (the GUI uses it for the progress bar and for Stop).
def send_file(link, data, progress_cb=None):
    """Transfer `data`, read it back and compare. Returns a result dict."""
    data = bytes(data)
    # Fingerprint of the original, taken before sending anything.
    sha_original = sha256(data)
    # Cut the file into 64-byte pieces (the last one may be shorter).
    chunks = [data[i:i + CHUNK_SIZE] for i in range(0, len(data), CHUNK_SIZE)]
    # New session: the board clears its per-file state and expects SEQ 0.
    link.reset()
    start_file(link, len(data))
    # Start the stopwatch for the throughput number (only the chunk sending is timed).
    t0 = time.monotonic()
    for i, chunk in enumerate(chunks):
        # Reliable send of one chunk. Raises SendFailed if it cannot be delivered.
        link.send_data(chunk)
        if progress_cb:
            progress_cb(i + 1, len(chunks))
    elapsed = time.monotonic() - t0
    # Board counters right after the transfer.
    stats = link.get_stats()
    # Read the file back from the board's buffer.
    readback = read_back(link, len(data))
    sha_reconstructed = sha256(readback)
    # CRC32 of the whole original file, to compare with the board's running data_crc.
    pc_crc = gp.crc32(data)
    return {
        "size": len(data),
        "chunks": len(chunks),
        "elapsed": elapsed,
        # Bytes per second. The `if elapsed > 0` avoids dividing by zero.
        "throughput": len(data) / elapsed if elapsed > 0 else 0.0,
        "pc_crc": pc_crc,
        "stats": stats,
        # Check 1: the board stored every chunk exactly once. Number of chunks,
        # number of bytes and the CRC32 over all stored bytes must match. The
        # board's data_crc is a running CRC over the accepted payloads, so a
        # chunk stored twice or missing would make it differ from pc_crc.
        "stored_ok": (stats["stored_chunks"] == len(chunks)
                      and stats["stored_bytes"] == len(data)
                      and stats["data_crc"] == pc_crc),
        "sha_original": sha_original,
        "sha_reconstructed": sha_reconstructed,
        # Check 2: the read-back copy is identical to the original (same SHA-256).
        "match": sha_original == sha_reconstructed,
    }


# run_checked_transfer(link, data, progress_cb) -> result dict + "passed".
# Called by the GUI and by the tests. It adds STATS before/after and the
# demo pass rules, see the three numbered points in the docstring.
def run_checked_transfer(link, data, progress_cb=None):
    """send_file() plus STATS before/after and the demo pass criteria:
    (1) every chunk stored exactly once (count, bytes, data CRC32 match),
    (2) reconstructed SHA-256 equals the original,
    (3) STM32 crc_errors increase equals packets the PC corrupted."""
    # Counters BEFORE the transfer. Most counters run since boot, so we need before and after to see what this transfer caused.
    before = link.get_stats()
    result = send_file(link, data, progress_cb)
    # after - before for the running counters (per-file ones are taken as they are).
    diff = gp.diff_stats(before, result["stats"])
    # How many packets the PC deliberately corrupted. getattr with a default {} also works for a plain GhostLinkPC that has no 'injected' dict.
    corrupted = getattr(link, "injected", {}).get("corruption", 0)
    result["before"] = before
    result["diff"] = diff
    result["corrupted"] = corrupted
    # Check 3: the board must have counted exactly as many CRC errors as we caused. That shows the CRC check caught every corruption and nothing else went wrong.
    result["crc_ok"] = diff["crc_errors"] == corrupted
    # PASS only if all three checks are true.
    result["passed"] = result["stored_ok"] and result["match"] and result["crc_ok"]
    return result
