#!/usr/bin/env python3
"""Stream a TENS stimulation paradime to the stimulator board over USB serial.

Paradimes are .txt files in tools/paradimes/. Each row of a file is one stimulus (1 ms apart on the board):
    <+ electrode> <- electrode>
    -40 40
    33 -33

Usage:
    python tools/stream_stim.py                      (choose from a list)
    python tools/stream_stim.py alternateSignNoise   (choose by name)
    python tools/stream_stim.py alternateSignNoise --port /dev/cu.usbserial-0001

Press Ctrl+C to stop stimulation immediately.

Requires pyserial:  pip install pyserial
"""

import argparse
import struct
import sys
import time
from pathlib import Path

import serial
from serial.tools import list_ports

DEFAULT_BAUD = 921600  # Must match kBaud in src/main.cpp.
ROW_PERIOD_S = 0.001
INT16_MIN, INT16_MAX = -32768, 32767
PARADIME_DIR = Path(__file__).resolve().parent / "paradimes"


def select_paradime(name=None):
    """Return the path of the named paradime, or ask the user to choose one."""
    paradimes = {p.stem: p for p in sorted(PARADIME_DIR.glob("*.txt"))}
    if not paradimes:
        sys.exit(f"No .txt paradimes found in {PARADIME_DIR}")
    names = list(paradimes)

    if name is not None:
        path = paradimes.get(name.removesuffix(".txt"))
        if path is None:
            sys.exit(f"Unknown paradime {name!r}. Available:\n  " + "\n  ".join(names))
        return path

    print("Paradimes:")
    for i, n in enumerate(names, 1):
        print(f"  {i}. {n}")
    try:
        choice = input("Select a number: ").strip()
    except (EOFError, KeyboardInterrupt):
        sys.exit("\nNo paradime selected.")
    if not choice.isdecimal() or not 1 <= int(choice) <= len(names):
        sys.exit(f"Invalid selection: {choice!r}")
    return paradimes[names[int(choice) - 1]]


def load_rows(path):
    """Parse the file into a list of packed 'R' row packets."""
    packets = []
    with open(path, "r") as f:
        for lineno, line in enumerate(f, 1):
            parts = line.replace(",", " ").split()
            if not parts:
                continue
            if len(parts) != 2:
                sys.exit(f"{path}:{lineno}: expected 2 columns, got {len(parts)}: {line.strip()!r}")
            try:
                pos, neg = (int(round(float(p))) for p in parts)
            except ValueError:
                sys.exit(f"{path}:{lineno}: not a number: {line.strip()!r}")
            if not (INT16_MIN <= pos <= INT16_MAX and INT16_MIN <= neg <= INT16_MAX):
                sys.exit(f"{path}:{lineno}: value out of int16 range: {line.strip()!r}")
            packets.append(b"R" + struct.pack("<hh", pos, neg))
    return packets


def pick_port():
    ports = [p for p in list_ports.comports() if p.vid is not None]
    if len(ports) == 1:
        return ports[0].device
    names = "\n  ".join(f"{p.device}  ({p.description})" for p in ports) or "(none found)"
    sys.exit(f"Could not pick a serial port automatically. Use --port. Candidates:\n  {names}")


class Board:
    def __init__(self, port, baud):
        self.ser = serial.Serial(port, baud, timeout=0)
        self.buf = bytearray()
        self.acks = 0

    def poll(self):
        """Read pending bytes; count acks and return any complete '#' text lines."""
        self.buf += self.ser.read(self.ser.in_waiting or 1)
        lines = []
        while self.buf:
            if self.buf[0] == ord("A"):
                self.acks += 1
                del self.buf[0]
            elif self.buf[0] == ord("#"):
                end = self.buf.find(b"\n")
                if end < 0:
                    break  # Incomplete line, wait for more bytes.
                lines.append(self.buf[1:end].decode(errors="replace").strip())
                del self.buf[: end + 1]
            else:
                # Boot-ROM log or noise: discard up to the next newline.
                end = self.buf.find(b"\n")
                if end < 0:
                    if len(self.buf) > 4096:
                        self.buf.clear()
                    break
                del self.buf[: end + 1]
        return lines

    def handshake(self, timeout=10.0):
        """Send hello until the board answers READY; return (window, ack_every)."""
        deadline = time.monotonic() + timeout
        next_hello = 0.0
        while time.monotonic() < deadline:
            if time.monotonic() >= next_hello:
                self.ser.write(b"H")
                next_hello = time.monotonic() + 0.5
            for line in self.poll():
                if line.startswith("READY"):
                    fields = dict(kv.split("=") for kv in line.split()[1:])
                    self.acks = 0
                    return int(fields["window"]), int(fields["ack"])
                print(f"board: {line}")
            time.sleep(0.01)
        sys.exit("No READY from board. Is the firmware flashed and the port correct?")

    def wait_for(self, prefixes, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            for line in self.poll():
                if line.startswith(prefixes):
                    return line
                print(f"board: {line}")
            time.sleep(0.01)
        return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("paradime", nargs="?", help="name of a paradime in tools/paradimes (omit to choose from a list)")
    ap.add_argument("--port", help="serial port (auto-detected if only one board is plugged in)")
    ap.add_argument("--baud", type=int, default=DEFAULT_BAUD)
    args = ap.parse_args()

    path = select_paradime(args.paradime)
    packets = load_rows(path)
    total = len(packets)
    print(f"Loaded {total} rows from {path.name} ({total * ROW_PERIOD_S:.1f} s of stimulation)")

    board = Board(args.port or pick_port(), args.baud)
    window, ack_every = board.handshake()
    print(f"Board ready (window={window} rows). Streaming... Ctrl+C to stop.")

    sent = 0
    start = time.monotonic()
    last_report = 0.0
    try:
        while sent < total:
            for line in board.poll():
                print(f"board: {line}")
            in_flight = sent - board.acks * ack_every
            room = window - in_flight
            if room > 0:
                n = min(room, total - sent)
                board.ser.write(b"".join(packets[sent : sent + n]))
                sent += n
            else:
                time.sleep(0.005)

            now = time.monotonic()
            if now - last_report >= 1.0:
                played = min(board.acks * ack_every, total)
                print(f"\r  {played}/{total} rows played ({100 * played / total:5.1f}%)  "
                      f"elapsed {now - start:6.1f} s", end="", flush=True)
                last_report = now

        board.ser.write(b"E")
        remaining_s = (sent - board.acks * ack_every) * ROW_PERIOD_S
        done = board.wait_for(("DONE",), timeout=remaining_s + 5.0)
        print()
        print(f"board: {done}" if done else "Timed out waiting for DONE from board.")
    except KeyboardInterrupt:
        board.ser.write(b"X")
        print("\nAborting...")
        stopped = board.wait_for(("STOPPED",), timeout=2.0)
        print(f"board: {stopped}" if stopped else "Sent stop; no confirmation from board.")
    finally:
        board.ser.close()


if __name__ == "__main__":
    main()
