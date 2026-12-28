#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Peter Christoffersen
# SPDX-License-Identifier: BSD-3-Clause
"""Receive-only monitor for a Feetech STS servo bus.

Opens a serial adapter attached to the servo bus without ever transmitting,
splits the stream into frames, verifies checksums and prints timestamped
requests and replies. Captures can be saved and replayed.

Timestamps come from the host and are only as fine as the USB adapter's
delivery (typically ~1 ms); use them for gaps and rates, not microseconds.
"""

import argparse
import sys
import time

INSTRUCTIONS = {
    0x01: "PING",
    0x02: "READ",
    0x03: "WRITE",
    0x04: "REG_WRITE",
    0x05: "ACTION",
    0x06: "RESET",
    0x82: "SYNC_READ",
    0x83: "SYNC_WRITE",
}
BROADCAST = 0xFE


class Decoder:
    """Byte-stream frame decoder: FF FF ID LEN CODE PARAMS... CHECKSUM."""

    def __init__(self):
        self.state = 0
        self.frame = bytearray()
        self.length = 0
        self.skipped = 0

    def feed(self, byte):
        """Returns (id, code, params, ok) when a frame completes, else None."""
        if self.state == 0:
            if byte == 0xFF:
                self.state = 1
            else:
                self.skipped += 1
        elif self.state == 1:
            if byte == 0xFF:
                self.state = 2
            else:
                self.skipped += 2
                self.state = 0
        elif self.state == 2:
            if byte != 0xFF:
                self.frame = bytearray([byte])
                self.state = 3
        elif self.state == 3:
            self.length = byte
            if byte < 2:
                self.skipped += 4
                self.state = 0
            else:
                self.frame.append(byte)
                self.state = 4
        else:
            self.frame.append(byte)
            if len(self.frame) == self.length + 2:
                self.state = 0
                ident, length, code = self.frame[0], self.frame[1], self.frame[2]
                params = bytes(self.frame[3:-1])
                ok = (~sum(self.frame[:-1]) & 0xFF) == self.frame[-1]
                return ident, code, params, ok
        return None


class Matcher:
    """Classifies frames as requests or replies on a shared half-duplex line."""

    REPLY_WINDOW_S = 0.1

    def __init__(self):
        self.pending = None  # (instruction, id, expected param count, ids, time)

    def classify(self, ident, code, params, now):
        p = self.pending
        if p and now - p[4] <= self.REPLY_WINDOW_S and len(params) == p[2]:
            inst, pid, _, ids, _ = p
            if inst == 0x82 and ident in ids:
                ids.discard(ident)
                if not ids:
                    self.pending = None
                return "reply"
            # After a broadcast PING, a frame shaped like a PING request is the next request,
            # not a reply (this misreads replies with status 0x01, a voltage error)
            looks_like_ping = inst == 0x01 and pid == BROADCAST and code == 0x01
            if inst != 0x82 and not looks_like_ping and (ident == pid or (inst == 0x01 and pid == BROADCAST)):
                if pid != BROADCAST:
                    self.pending = None
                return "reply"
        self.on_request(ident, code, params, now)
        return "request"

    def on_request(self, ident, code, params, now):
        self.pending = None
        if code == 0x01:
            self.pending = (code, ident, 0, set(), now)
        elif code == 0x02 and len(params) >= 2 and ident != BROADCAST:
            self.pending = (code, ident, params[1], set(), now)
        elif code == 0x82 and len(params) >= 2:
            self.pending = (code, ident, params[1], set(params[2:]), now)
        elif code in (0x03, 0x04, 0x05) and ident != BROADCAST:
            self.pending = (code, ident, 0, set(), now)


def describe(kind, ident, code, params):
    if kind == "request":
        name = INSTRUCTIONS.get(code, f"INST_{code:02X}")
        detail = ""
        if code in (0x02,) and len(params) >= 2:
            detail = f"addr {params[0]} len {params[1]}"
        elif code in (0x03, 0x04) and params:
            detail = f"addr {params[0]} data {params[1:].hex(' ')}"
        elif code == 0x82 and len(params) >= 2:
            detail = f"addr {params[0]} len {params[1]} ids {list(params[2:])}"
        elif code == 0x83 and len(params) >= 2:
            addr, n = params[0], params[1]
            chunks = [params[2 + i:2 + i + n + 1] for i in range(0, len(params) - 2, n + 1)]
            detail = f"addr {addr} len {n} " + " ".join(f"[{c[0]}: {c[1:].hex(' ')}]" for c in chunks)
        return f"-> {name:<10} id {ident:3d} {detail}"
    status = f" status 0x{code:02X}" if code else ""
    return f"<- REPLY      id {ident:3d} {params.hex(' ')}{status}"


def run(chunks, out=sys.stdout):
    """chunks: iterable of (timestamp, bytes)."""
    dec = Decoder()
    matcher = Matcher()
    start = None
    last = None
    for ts, data in chunks:
        if start is None:
            start = ts
        for b in data:
            result = dec.feed(b)
            if result is None:
                continue
            ident, code, params, ok = result
            gap = "" if last is None else f"+{(ts - last) * 1000:7.2f}"
            last = ts
            prefix = f"{(ts - start) * 1000:10.2f} ms {gap:>9}"
            if not ok:
                print(f"{prefix}  !! BAD CHECKSUM id {ident} code 0x{code:02X} {params.hex(' ')}", file=out)
                continue
            kind = matcher.classify(ident, code, params, ts)
            print(f"{prefix}  {describe(kind, ident, code, params)}", file=out)
        if dec.skipped:
            print(f"{(ts - start) * 1000:10.2f} ms            ?? {dec.skipped} noise bytes", file=out)
            dec.skipped = 0


def capture(port, baud, duration, raw_file):
    import serial  # pyserial

    ser = serial.Serial()
    ser.port = port
    ser.baudrate = baud
    ser.timeout = 0.01
    # Never drive control lines: some adapters reset or switch direction on them
    ser.dtr = False
    ser.rts = False
    ser.open()
    end = None if duration is None else time.monotonic() + duration
    try:
        while end is None or time.monotonic() < end:
            data = ser.read(4096)
            if data:
                ts = time.monotonic()
                if raw_file:
                    raw_file.write(f"{ts:.6f} {data.hex()}\n")
                    raw_file.flush()
                yield ts, data
    finally:
        ser.close()


def replay(path):
    with open(path) as f:
        for line in f:
            ts, hexdata = line.split()
            yield float(ts), bytes.fromhex(hexdata)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("-p", "--port", default="/dev/ttyACM0", help="monitor serial port")
    parser.add_argument("-b", "--baud", type=int, default=1000000)
    parser.add_argument("-d", "--duration", type=float, help="stop after this many seconds")
    parser.add_argument("--raw", help="also save the capture to this file")
    parser.add_argument("--replay", help="decode a saved capture instead of a port")
    args = parser.parse_args()

    if args.replay:
        run(replay(args.replay))
        return
    raw_file = open(args.raw, "w") if args.raw else None
    try:
        run(capture(args.port, args.baud, args.duration, raw_file))
    except KeyboardInterrupt:
        pass
    finally:
        if raw_file:
            raw_file.close()


if __name__ == "__main__":
    main()
