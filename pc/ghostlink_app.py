# =====================================================================
# ghostlink_app.py  -  the GhostLink window (the program you run)
# =====================================================================
# WHAT THIS FILE DOES
#   A desktop window (built with Tkinter, Python's standard GUI toolkit)
#   that lets you: choose the COM port, choose a file (or built-in test
#   data), tick faults to inject, send the file, run the 7-case demo,
#   press LED test buttons, and watch live counters, SHA-256 hashes and a
#   log. A PASS means the board stored the file exactly once, the file
#   read back is identical, and the board counted every corruption.
#
# HOW IT FITS IN THE PROJECT
#   PC app (this file) -> USB -> ST-LINK -> UART -> STM32 board.
#   Double-click "Start GhostLink.bat" to start it.
#
# FILES IT USES
#   gl_protocol (frame constants), gl_sender (GhostLinkPC, SendFailed),
#   gl_faults (FaultyLink, FAULTS), gl_file (run_checked_transfer,
#   sha256, test_data).
#
# WHY A WORKER THREAD AND A QUEUE
#   thread = a second worker running at the same time as the window, so
#   the window does not freeze while a transfer takes seconds. But
#   Tkinter widgets may only be touched from the main thread. So the
#   worker never touches the window: it puts small messages into a queue
#   (a thread-safe mailbox), and the main thread reads that queue every
#   100 ms (poll_queue) and updates the window. 100 ms = 10 times per
#   second: fast enough to look live, cheap for the CPU.
# =====================================================================
"""GhostLink monitoring app (Tkinter).

The transfer runs in a worker thread; it sends messages to the GUI through a
queue that is polled every 100 ms (Tkinter widgets are only touched from the
main thread).
"""
# Library helpers:
#   datetime  = time stamps for the log lines
#   queue     = the thread-safe mailbox between worker and window
#   struct    = packs numbers into bytes (used for the bad READ_REQ test)
#   threading = the worker thread and the Stop flag (Event)
#   tkinter   = the window toolkit: tk = basic widgets, ttk = nicer themed
#               widgets, filedialog / messagebox = standard dialogs
import datetime
import queue
import struct
import threading
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

# pyserial helper that lists the COM ports on this PC.
import serial.tools.list_ports

# Our own modules (see the header). gp = protocol constants and helpers.
import gl_protocol as gp
from gl_faults import FAULTS, FaultyLink
from gl_file import run_checked_transfer, sha256, test_data
from gl_sender import GhostLinkPC, SendFailed

# Each fault has its own chunk index (0-based)
# Which chunk (0-based, counted from RESET) each fault hits when its box
# is ticked. Each fault has its own chunk, so in the "all five" case the
# faults do not overlap and every one can be seen separately in the log.
FAULT_CHUNKS = {"corruption": 3, "loss": 7, "duplicate": 10,
                "ack_loss": 12, "interruption": 15}

# The demo runs these 7 cases in order with the same test data: a clean
# run, each fault alone, then all five together. (label, fault names)
DEMO_CASES = [
    ("D0 clean", []),
    ("D1 corruption", ["corruption"]),
    ("D2 loss", ["loss"]),
    ("D3 duplicate", ["duplicate"]),
    ("D4 ACK loss", ["ack_loss"]),
    ("D5 interruption", ["interruption"]),
    ("D6 all five", list(FAULTS)),
]

# Names of the numbers in the "PC side" box: the counters of GhostLinkPC
# plus one "injected_<fault>" per fault (how often that fault was really
# applied).
PC_FIELDS = ["sent", "chunks_ok", "retransmissions", "timeouts", "acks_received",
             "nacks_received", "crc_nacks", "ignored_acks", "stale_replies",
             "send_failed"] + ["injected_" + f for f in FAULTS]


# Raised inside the worker thread when the user presses Stop. It is not
# a real error: it unwinds the transfer cleanly (the "finally" blocks
# still close the port).
class StopRequested(Exception):
    pass


# App = the whole window. `root` is the main Tk window object.
class App:
    def __init__(self, root):
        self.root = root
        root.title("GhostLink")
        # The mailbox: the worker puts (kind, value) messages, poll_queue() reads them on the main thread.
        self.q = queue.Queue()
        # The current worker thread, or None when nothing is running.
        self.worker = None
        # An Event is a thread-safe on/off flag. The Stop button sets it; the worker checks it.
        self.stop_flag = threading.Event()
        # The name of the connected COM port (None = not connected).
        self.port = None              # connected port name
        self.file_data = None
        self.log_lines = []
        # Create all the widgets.
        self.build()
        self.refresh_ports()
        # root.after(ms, f) means "call f in ms milliseconds". This starts the 100 ms polling loop.
        root.after(100, self.poll_queue)
        # If the port list contains the ST-LINK virtual COM port (the Nucleo's
        # USB serial), connect by itself after 300 ms so the window can appear
        # first. replace("-", "") makes "ST-LINK" and "STLink" both match.
        if "stlink" in self.port_var.get().lower().replace("-", ""):
            root.after(300, self.toggle_connect)      # board found: connect without a click

    # ---------------- layout ----------------
    # Creates the layout, top to bottom: port row, file row, fault checkboxes,
    # LED test buttons, action buttons + progress bar, counter boxes, SHA-256
    # fields, log. pack() and grid() are Tkinter's ways to place widgets.
    def build(self):
        top = ttk.Frame(self.root, padding=4)
        top.pack(fill="x")
        ttk.Label(top, text="COM port:").pack(side="left")
        self.port_var = tk.StringVar()
        self.port_box = ttk.Combobox(top, textvariable=self.port_var, width=30, state="readonly")
        self.port_box.pack(side="left", padx=4)
        ttk.Button(top, text="Refresh", command=self.refresh_ports).pack(side="left")
        self.connect_btn = ttk.Button(top, text="Connect", command=self.toggle_connect)
        self.connect_btn.pack(side="left", padx=4)
        self.status = tk.Label(top, text="Disconnected", bg="grey", fg="white", width=14)
        self.status.pack(side="left", padx=4)

        frow = ttk.Frame(self.root, padding=4)
        frow.pack(fill="x")
        ttk.Button(frow, text="Browse file...", command=self.browse).pack(side="left")
        ttk.Button(frow, text="Use test data (2000 B)", command=self.use_test_data).pack(side="left", padx=4)
        self.file_label = ttk.Label(frow, text="")
        self.file_label.pack(side="left", padx=4)

        # One checkbox per fault. A ticked fault is injected at its chunk in FAULT_CHUNKS.
        fault_row = ttk.LabelFrame(self.root, text="Faults (first attempt only)", padding=4)
        fault_row.pack(fill="x", padx=4)
        self.fault_vars = {}
        for name in FAULTS:
            var = tk.BooleanVar()
            self.fault_vars[name] = var
            ttk.Checkbutton(fault_row, text="%s @ chunk %d" % (name, FAULT_CHUNKS[name]),
                            variable=var).pack(side="left", padx=4)

        self.action_btns = []

        brow = ttk.Frame(self.root, padding=4)
        brow.pack(fill="x")
        self.send_btn = ttk.Button(brow, text="Send file", command=self.send_file)
        self.send_btn.pack(side="left")
        self.demo_btn = ttk.Button(brow, text="Run demo", command=self.run_demo)
        self.demo_btn.pack(side="left", padx=4)
        # Buttons that must be greyed out while a worker thread is running (poll_queue does this).
        self.action_btns += [self.send_btn, self.demo_btn, self.connect_btn]
        ttk.Button(brow, text="Stop", command=self.stop).pack(side="left")
        ttk.Button(brow, text="Export log", command=self.export_log).pack(side="left", padx=4)
        self.progress = ttk.Progressbar(brow, length=250, maximum=1)
        self.progress.pack(side="left", padx=8)

        counters = ttk.Frame(self.root, padding=4)
        counters.pack(fill="x")
        # Two boxes of live numbers: left = PC side, right = STM32 side (from STATS).
        self.pc_vars = self.counter_box(counters, "PC side (injected / observed)", PC_FIELDS)
        self.stm_vars = self.counter_box(counters, "STM32 side (STATS: change, per-file absolute)",
                                         gp.STATS_FIELDS)

        # SHA-256 = a fingerprint of the data. If the file read back from the
        # board has the same fingerprint as the original, the board stored it
        # without a single changed bit.
        hashes = ttk.LabelFrame(self.root, text="SHA-256", padding=4)
        hashes.pack(fill="x", padx=4)
        self.sha_orig = tk.StringVar()
        self.sha_recon = tk.StringVar()
        ttk.Label(hashes, text="Original:").grid(row=0, column=0, sticky="w")
        ttk.Label(hashes, textvariable=self.sha_orig, font=("Consolas", 9)).grid(row=0, column=1, sticky="w")
        ttk.Label(hashes, text="Reconstructed:").grid(row=1, column=0, sticky="w")
        ttk.Label(hashes, textvariable=self.sha_recon, font=("Consolas", 9)).grid(row=1, column=1, sticky="w")
        self.match_label = tk.Label(hashes, text="", width=10, font=("Segoe UI", 11, "bold"))
        self.match_label.grid(row=0, column=2, rowspan=2, padx=8)

        logf = ttk.LabelFrame(self.root, text="Log", padding=4)
        logf.pack(fill="both", expand=True, padx=4, pady=4)
        # The scrolling log area with a scrollbar.
        self.log_text = tk.Text(logf, height=14, font=("Consolas", 9))
        scroll = ttk.Scrollbar(logf, command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=scroll.set)
        self.log_text.pack(side="left", fill="both", expand=True)
        scroll.pack(side="right", fill="y")

    # Builds a titled box with one "name: value" row per field. Returns a dict
    # name -> StringVar (a variable a label shows; .set() changes the text).
    def counter_box(self, parent, title, fields):
        box = ttk.LabelFrame(parent, text=title, padding=4)
        box.pack(side="left", fill="both", expand=True, padx=2)
        variables = {}
        for i, name in enumerate(fields):
            var = tk.StringVar(value="-")
            variables[name] = var
            # 9 rows per column, then a new column of (name, value) pairs.
            ttk.Label(box, text=name + ":").grid(row=i % 9, column=(i // 9) * 2, sticky="w")
            ttk.Label(box, textvariable=var, width=12).grid(row=i % 9, column=(i // 9) * 2 + 1, sticky="w")
        return variables

    # ---------------- helpers (main thread) ----------------
    # Adds one time-stamped line to the log window and to log_lines (for the
    # export). MAIN THREAD ONLY. The worker uses wlog() instead. The [:-3]
    # cuts microseconds down to milliseconds.
    def log(self, text):
        line = "%s  %s" % (datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3], text)
        self.log_lines.append(line)
        self.log_text.insert("end", line + "\n")
        self.log_text.see("end")

    # Fills the port list from the PC's COM ports and selects the ST-LINK one if present.
    def refresh_ports(self):
        ports = list(serial.tools.list_ports.comports())
        names = ["%s - %s" % (p.device, p.description) for p in ports]
        self.port_box["values"] = names
        # Prefer the ST-LINK port, otherwise take the first port.
        preferred = [n for n in names if "stlink" in n.lower().replace("-", "")]
        if preferred:
            self.port_var.set(preferred[0])
        elif names:
            self.port_var.set(names[0])

    # True while a worker thread is running (used to block a second action).
    def busy(self):
        return self.worker is not None and self.worker.is_alive()

    # Connect / Disconnect button. Connecting runs in a worker thread because
    # the test (asking for STATS) can take up to 6 x 0.3 s and would freeze
    # the window.
    def toggle_connect(self):
        if self.busy():
            return
        # Already connected, so this click means Disconnect. Between actions no
        # port stays open (each action opens its own link), so we only forget the
        # port name.
        if self.port:
            self.port = None
            self.connect_btn.config(text="Connect")
            self.status.config(text="Disconnected", bg="grey")
            self.log("Disconnected")
            return
        if not self.port_var.get():
            messagebox.showerror("GhostLink", "No COM port selected")
            return
        # The box text is like "COM10 - description". Keep only "COM10".
        port = self.port_var.get().split(" - ")[0]
        self.start_worker(self.connect_worker, port)

    # Lets the user pick any file to send. The board's buffer holds 16 KB, so
    # a bigger (or empty) file will be refused by the board. We only warn.
    def browse(self):
        path = filedialog.askopenfilename()
        if not path:
            return
        with open(path, "rb") as f:
            data = f.read()
        if len(data) == 0 or len(data) > gp.MAX_FILE_SIZE:
            self.log("Note: file is %d bytes; the board accepts 1..%d (it will refuse)"
                     % (len(data), gp.MAX_FILE_SIZE))
        self.file_data = data
        self.file_label.config(text="%s (%d bytes)" % (path, len(data)))

    # Uses the built-in 2000-byte test data (the same every time).
    def use_test_data(self):
        self.file_data = test_data(2000)
        self.file_label.config(text="built-in test data (2000 bytes)")

    # Returns the ticked faults as {"corruption": {3}, ...}: fault name -> set of chunk numbers.
    def chosen_faults(self):
        return {n: {FAULT_CHUNKS[n]} for n, v in self.fault_vars.items() if v.get()}

    # "Send file" button: starts a worker thread.
    def send_file(self):
        if self.ready():
            faults = self.chosen_faults()
            self.start_worker(self.transfer_worker, self.file_data, faults)

    # "Run demo" button: runs the 7 DEMO_CASES in a worker thread.
    def run_demo(self):
        if self.ready():
            self.start_worker(self.demo_worker, test_data(2000))

    # Checks before any action: no worker running, connected, and a file
    # chosen (otherwise the built-in test data is used). Returns True if OK.
    def ready(self):
        if self.busy():
            return False
        if not self.port:
            messagebox.showerror("GhostLink", "Connect first")
            return False
        if self.file_data is None:
            self.use_test_data()
        return True

    # A thread cannot be killed safely, so Stop only sets a flag. progress_cb
    # checks it after every chunk and raises StopRequested.
    def stop(self):
        if self.busy():
            self.stop_flag.set()
            self.log("Stop requested (takes effect after the current chunk)")

    # Saves the whole log as a text file.
    def export_log(self):
        path = filedialog.asksaveasfilename(defaultextension=".txt",
                                            initialfile="ghostlink_log.txt")
        if path:
            with open(path, "w", encoding="utf-8") as f:
                f.write("\n".join(self.log_lines) + "\n")
            self.log("Log exported to %s" % path)

    # Starts `target` in a new thread. daemon=True means the thread is
    # stopped automatically when the window is closed, so the program never
    # hangs on exit.
    def start_worker(self, target, *args):
        self.stop_flag.clear()
        self.worker = threading.Thread(target=target, args=args, daemon=True)
        self.worker.start()

    # ---------------- queue handling ----------------
    # Runs every 100 ms on the main thread. Reads all waiting messages from
    # the worker and updates the window. This is the only place where worker
    # results reach the widgets. At the end it schedules itself again.
    def poll_queue(self):
        try:
            # Handle every message waiting right now. Each message is (kind, value).
            while True:
                # get_nowait() never waits. It raises queue.Empty when no message is left.
                kind, value = self.q.get_nowait()
                if kind == "log":
                    self.log(value)
                # The connect test worked: remember the port and update the button and status.
                elif kind == "connected":
                    self.port = value
                    self.connect_btn.config(text="Disconnect")
                    self.status.config(text="Connected", bg="green")
                elif kind == "connect_failed":
                    self.status.config(text="No answer", bg="red")
                # Move the progress bar.
                elif kind == "progress":
                    done, total = value
                    self.progress.config(maximum=total, value=done)
                # Update the PC-side counters (counters missing from the message show 0).
                elif kind == "pc":
                    for name, var in self.pc_vars.items():
                        var.set(str(value.get(name, 0)))
                # Update the STM32-side counters (the STATS difference of this transfer).
                elif kind == "stm":
                    for name, var in self.stm_vars.items():
                        v = value[name]
                        # data_crc is a CRC value, so it is shown in hex; the others as plain numbers.
                        var.set("0x%08X" % v if name == "data_crc" else str(v))
                # Show both SHA-256 values. MATCH/MISMATCH appears only when the
                # reconstructed hash exists (an empty one means a transfer just started).
                elif kind == "hash":
                    orig, recon = value
                    self.sha_orig.set(orig)
                    self.sha_recon.set(recon)
                    if recon:
                        ok = orig == recon
                        self.match_label.config(text="MATCH" if ok else "MISMATCH",
                                                fg="white", bg="green" if ok else "red")
                    else:
                        self.match_label.config(text="", bg=self.root.cget("bg"))
        # No more messages this round. This is normal, not an error.
        except queue.Empty:
            pass
        # buttons are greyed out while a transfer or test is running
        for b in self.action_btns:
            b.config(state="disabled" if self.busy() else "normal")
        # Schedule the next poll. This is how the loop keeps going.
        self.root.after(100, self.poll_queue)

    # ---------------- worker thread code ----------------
    # Log from the WORKER thread: it only puts a message on the queue. It never touches a widget.
    def wlog(self, text):
        self.q.put(("log", text))

    # Worker: opens the port, asks the board for STATS and reports success or
    # failure. The link is closed again at once; later actions open their own.
    def connect_worker(self, port):
        link = None
        try:
            link = GhostLinkPC(port)
            stats = link.get_stats()
            self.wlog("Connected to %s, STM32 answered STATS (frames_ok=%d)"
                      % (port, stats["frames_ok"]))
            self.q.put(("connected", port))
        except Exception as e:
            self.wlog("Connect to %s failed: %s" % (port, e))
            self.q.put(("connect_failed", None))
        # Always close the port, whether the transfer worked or not.
        finally:
            if link:
                link.close()

    # Called by send_file() after every chunk (in the worker thread). Sends
    # the progress to the window and checks the Stop flag.
    def progress_cb(self, done, total):
        self.q.put(("progress", (done, total)))
        if self.stop_flag.is_set():
            raise StopRequested()

    # Runs ONE real transfer with readback on a new FaultyLink and reports
    # everything to the window. Returns True for PASS, False for FAIL.
    # Used by "Send file" and by every demo case.
    def one_transfer(self, label, data, faults):
        """One real transfer with readback on a new FaultyLink. Returns pass/fail."""
        # Show the original fingerprint now and clear the reconstructed one.
        self.q.put(("hash", (sha256(data), "")))
        # A fresh link for every transfer. With an empty faults dict it behaves like a normal link.
        link = FaultyLink(self.port, faults=faults, log=self.wlog)
        try:
            self.wlog("%s: %d bytes, faults=%s" % (label, len(data),
                      ", ".join("%s@%s" % (k, sorted(v)) for k, v in faults.items()) or "none"))
            r = run_checked_transfer(link, data, self.progress_cb)
        # The user pressed Stop. Log it and pass it upward so the caller ends too.
        except StopRequested:
            self.wlog("%s: stopped by user" % label)
            raise
        # SendFailed = the protocol gave up (no ACK after 6 attempts, or a NACK
        # that is not a CRC error). OSError = a serial port problem. Either way:
        # report FAIL but still show the PC counters.
        except (SendFailed, OSError) as e:
            self.wlog("%s: FAILED - %s" % (label, e))
            self.publish_pc(link)
            return False
        # Always release the port, even after an error or Stop.
        finally:
            link.close()
        # Success path: send counters, STM32 STATS difference and both hashes to the window.
        self.publish_pc(link)
        self.q.put(("stm", r["diff"]))
        self.q.put(("hash", (r["sha_original"], r["sha_reconstructed"])))
        self.wlog("%s: %d chunks in %.2f s (%.0f B/s); stored %d chunks / %d bytes, "
                  "data CRC STM32 0x%08X vs PC 0x%08X"
                  % (label, r["chunks"], r["elapsed"], r["throughput"],
                     r["stats"]["stored_chunks"], r["stats"]["stored_bytes"],
                     r["stats"]["data_crc"], r["pc_crc"]))
        self.wlog("%s: STM32 crc_errors +%d, PC corrupted %d; duplicates +%d; SHA-256 %s"
                  % (label, r["diff"]["crc_errors"], r["corrupted"], r["diff"]["duplicates"],
                     "MATCH" if r["match"] else "MISMATCH"))
        self.wlog("%s: %s" % (label, "PASS" if r["passed"] else "FAIL"))
        # True only if all three checks passed (see gl_file.run_checked_transfer).
        return r["passed"]

    # Sends the PC-side counters (plus how many faults were injected) to the window.
    def publish_pc(self, link):
        values = dict(link.counters)
        for name in FAULTS:
            values["injected_" + name] = link.injected[name]
        self.q.put(("pc", values))

    # Worker for the "Send file" button. It catches every error so the thread
    # never dies silently; the message goes to the log.
    def transfer_worker(self, data, faults):
        try:
            self.one_transfer("Send file", data, faults)
        except StopRequested:
            pass
        except Exception as e:
            self.wlog("Error: %s" % e)

    # Worker for "Run demo": runs the 7 cases one after the other, collects
    # PASS/FAIL for each and logs a summary at the end.
    def demo_worker(self, data):
        results = []
        try:
            for label, names in DEMO_CASES:
                # Turn the fault names of this case into {name: {chunk}}.
                faults = {n: {FAULT_CHUNKS[n]} for n in names}
                results.append((label, self.one_transfer(label, data, faults)))
                if self.stop_flag.is_set():
                    raise StopRequested()
        except StopRequested:
            self.wlog("Demo stopped")
        except Exception as e:
            self.wlog("Error: %s" % e)
        self.wlog("Demo summary: " + ", ".join("%s %s" % (l, "PASS" if ok else "FAIL")
                                               for l, ok in results))
        # True counts as 1, so the sum is the number of passed cases.
        passed = sum(ok for _, ok in results)
        self.wlog("Demo result: %d/%d cases passed" % (passed, len(DEMO_CASES)))


# Creates the window and starts Tkinter's event loop (mainloop runs until the window is closed).
def main():
    root = tk.Tk()
    App(root)
    root.mainloop()


# Run main() only when this file is started directly (for example by the .bat file), not when it is imported.
if __name__ == "__main__":
    main()
