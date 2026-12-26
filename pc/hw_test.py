# =====================================================================
# hw_test.py  -  automatic test against the REAL board (needs hardware)
# =====================================================================
# WHAT THIS FILE DOES
#   A command-line test. It checks the CRC function, the board's STATS
#   answer, a clean 4000-byte transfer, each of the five faults and the
#   board's refusals (NACK 6, 7, 8). It prints PASS or FAIL per check and
#   a total, and exits with a non-zero code if anything failed.
#   Run:  python hw_test.py COM10
#
# HOW IT FITS IN THE PROJECT
#   PC (this script) -> USB -> ST-LINK -> UART -> STM32 board (COM10).
#   It does the same things as the GUI demo but without a window, so it
#   can be repeated and read as plain text. test_offline.py does similar
#   checks against a fake board with no hardware.
#
# FILES IT USES
#   gl_protocol, gl_faults (FaultyLink), gl_file (run_checked_transfer,
#   start_file, test_data), gl_sender (GhostLinkPC, SendFailed).
# =====================================================================
"""Hardware test for GhostLink.  Usage:  python hw_test.py COM10

Prints PASS/FAIL per check and a total; exits nonzero on any failure.
"""
import sys
import time

import gl_protocol as gp
from gl_faults import FaultyLink
from gl_file import run_checked_transfer, start_file, test_data
from gl_sender import GhostLinkPC, SendFailed

# Every check() adds True/False here; main() counts them at the end.
results = []


# Records one result and prints "PASS name detail" or "FAIL name detail".
def check(name, ok, detail=""):
    results.append(ok)
    print("%s  %s  %s" % ("PASS" if ok else "FAIL", name, detail))


# Opens the link, looks for the board's text banner (only visible right
# after a reset), then asks for STATS to prove the board answers frames.
def banner_and_stats(port):
    link = GhostLinkPC(port)
    try:
        # The board does not reboot when the port opens, so the banner is
        # only seen if it was just reset. Look briefly, then ask for STATS.
        time.sleep(0.3)
        raw = link.ser.read(link.ser.in_waiting or 1)
        if b"SELFTEST FAIL" in raw:
            check("banner", False, "board reports CRC SELFTEST FAIL")
        else:
            check("banner (optional)", True,
                  "seen" if b"GHOSTLINK READY" in raw else "not seen (board already running)")
        stats = link.get_stats()
        check("STATS_REQ answered", True, "frames_ok=%d" % stats["frames_ok"])
    except SendFailed as e:
        check("STATS_REQ answered", False, str(e))
    finally:
        link.close()


# A fault-free 4000-byte transfer: stored once, SHA-256 equal, no unexpected CRC errors.
def clean_transfer(port):
    link = GhostLinkPC(port)
    try:
        r = run_checked_transfer(link, test_data(4000))
        check("clean 4000-byte transfer", r["stored_ok"] and r["crc_ok"],
              "chunks=%d stored=%d bytes=%d %.2f s"
              % (r["chunks"], r["stats"]["stored_chunks"], r["stats"]["stored_bytes"], r["elapsed"]))
        check("clean SHA-256 match", r["match"], r["sha_reconstructed"][:16])
    except SendFailed as e:
        check("clean 4000-byte transfer", False, str(e))
    finally:
        link.close()


# Runs one transfer with fault `name` injected at chunks 3 and 7. `expect`
# is a small function that checks the counters typical for that fault.
# The case passes if the transfer passed, the fault was injected exactly
# twice, and the expected counters are right.
def fault_case(port, name, expect):
    # Two injections per fault, at chunks 3 and 7.
    link = FaultyLink(port, faults={name: {3, 7}})
    try:
        r = run_checked_transfer(link, test_data(2000))
        d = r["diff"]
        # All three demo checks + exactly 2 injections + the fault-specific check.
        ok = r["passed"] and link.injected[name] == 2 and expect(link, d)
        check("fault %s" % name, ok,
              "injected=%d retrans=%d timeouts=%d stm_dup=%d stm_crc=%d SHA %s"
              % (link.injected[name], link.counters["retransmissions"],
                 link.counters["timeouts"], d["duplicates"], d["crc_errors"],
                 "MATCH" if r["match"] else "MISMATCH"))
    except SendFailed as e:
        check("fault %s" % name, False, str(e))
    finally:
        link.close()


# Sends things the board must refuse and checks the NACK code:
#   too big file -> NACK 7, read with nothing stored -> NACK 8,
#   out-of-order sequence number -> NACK 6.
def rejections(port):
    link = GhostLinkPC(port)
    try:
        link.reset()
        try:
            # 16385 bytes: one more than the board's 16 KB buffer. start_file raises SendFailed and e.reason holds the NACK code.
            start_file(link, gp.MAX_FILE_SIZE + 1)
            check("oversize FILE_START -> NACK 7", False, "was ACKed")
        except SendFailed as e:
            check("oversize FILE_START -> NACK 7", e.reason == gp.NACK_TOO_BIG, str(e))

        link.reset()
        # Right after RESET nothing is stored, so reading 10 bytes is out of range.
        pkt = link.request(gp.READ_REQ, gp.read_req_payload(0, 10))
        check("bad READ_REQ -> NACK 8",
              pkt.ptype == gp.NACK and pkt.nack_reason == gp.NACK_BAD_RANGE, str(pkt))

        link.reset()
        # Send 10 good chunks (SEQ 0..9), so the board now expects SEQ 10.
        for i in range(10):
            link.send_data(bytes([i]) * 8)
        # SEQ 15 is wrong (10 expected). exchange() returns the NACK so we can look at its reason.
        pkt = link.exchange(gp.DATA, 15, b"out of order", (gp.ACK,))
        check("out-of-order seq 15 (expected 10) -> NACK 6",
              pkt.ptype == gp.NACK and pkt.nack_reason == gp.NACK_BAD_SEQ, str(pkt))
    except SendFailed as e:
        check("rejection tests", False, str(e))
    finally:
        link.close()


# Runs all checks in order. Return value = exit code: 2 = no port given,
# 0 = every check passed, 1 = at least one failed.
def main():
    if len(sys.argv) < 2:
        print("usage: python hw_test.py COM10")
        return 2
    # The COM port name given on the command line, e.g. COM10.
    port = sys.argv[1]
    check("CRC self-test vector 0xCBF43926", gp.crc32(b"123456789") == 0xCBF43926)
    banner_and_stats(port)
    clean_transfer(port)
    # Corruption: the board must count 2 CRC errors and we must see 2 CRC NACKs.
    fault_case(port, "corruption",
               lambda l, d: d["crc_errors"] == 2 and l.counters["crc_nacks"] == 2)
    # Loss: at least 2 timeouts (frames never arrived, so no answer). ">=" because a real link may add extras.
    fault_case(port, "loss", lambda l, d: l.counters["timeouts"] >= 2)
    # Duplicate: the board must count 2 duplicates (and still store each chunk once).
    fault_case(port, "duplicate", lambda l, d: d["duplicates"] == 2)
    # ACK loss: 2 ACKs ignored, so 2 resends, and the board counts 2 duplicates.
    fault_case(port, "ack_loss",
               lambda l, d: d["duplicates"] == 2 and l.counters["ignored_acks"] == 2)
    # Interruption: at least 2 timeouts and 2 resends (the replies were lost while the port was closed).
    fault_case(port, "interruption",
               lambda l, d: l.counters["timeouts"] >= 2 and l.counters["retransmissions"] >= 2)
    rejections(port)
    passed = sum(results)
    print("\nTOTAL: %d/%d checks passed" % (passed, len(results)))
    return 0 if passed == len(results) else 1


if __name__ == "__main__":
    # Use main()'s result as the program's exit code (0 = success).
    sys.exit(main())
