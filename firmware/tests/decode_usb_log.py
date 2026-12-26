#!/usr/bin/env python3
"""Analyses the USB output of an NDH_Zenit board (F:<base64> lines) without the app.

Usage:
    python3 firmware/tests/decode_usb_log.py out.txt
where out.txt is text copied from the Serial Monitor (Arduino IDE 2). Timestamps at the start of
lines are fine. The script checks base64, frame sequence and lengths, assembles each shot from its
chunks and verifies CRC-16/CCITT-FALSE. It uses only the Python 3 standard library.
Exit code 0 = every shot has a correct CRC and at least one shot was found, otherwise 1.
"""
import base64
import binascii
import re
import struct
import sys

TYPES = {0x01: "SHOT_HEADER", 0x02: "SHOT_CHUNK", 0x03: "SHOT_END", 0x10: "STATUS", 0x20: "LIVE", 0x30: "ERROR"}
ERRORS = {1: "IMU not responding", 2: "gyro calibration failed (motion)", 3: "barrel axis calibration failed",
          4: "unknown shot", 5: "memory full"}


def crc16(data):
    return binascii.crc_hqx(data, 0xFFFF)   # CRC-16/CCITT-FALSE


def main(path):
    with open(path, encoding="utf-8", errors="replace") as fh:
        text = fh.read()
    frames = []
    bad = 0
    for line in text.splitlines():
        m = re.search(r"F:([A-Za-z0-9+/=]+)\s*$", line)
        if not m:
            if "F:" in line:
                bad += 1
                print("! F: line has invalid content:", line[:80])
            continue
        try:
            raw = base64.b64decode(m.group(1), validate=True)
        except Exception as e:  # noqa
            bad += 1
            print("! bad base64:", line[:80], e)
            continue
        if len(raw) < 2:
            bad += 1
            continue
        frames.append(raw)

    print("frames: %d, bad lines: %d" % (len(frames), bad))
    counts = {}
    for f in frames:
        counts[f[0]] = counts.get(f[0], 0) + 1
    for t in sorted(counts):
        print("  %-12s %d" % (TYPES.get(t, "0x%02X" % t), counts[t]))

    # the frame sequence (modulo 256) must be continuous
    gaps = 0
    for a, b in zip(frames, frames[1:]):
        if b[1] != (a[1] + 1) & 255:
            gaps += 1
    print("skipped sequence numbers: %d%s" % (gaps, "" if gaps == 0 else "   <-- a frame was lost or interrupted"))

    shots_ok = 0
    shots = 0
    cur = None
    for f in frames:
        t = f[0]
        if t == 0x01:
            if len(f) != 58 or f[2:4] != b"DF":
                print("! SHOT_HEADER has a wrong length or magic (%d B)" % len(f))
                cur = None
                continue
            p = f[2:]
            (ver, sid, n, t0, rate10, dps, g_lsb) = struct.unpack_from("<BHHHHff", p, 2)
            bias = struct.unpack_from("<3f", p, 19)
            peak_jerk, peak_mic, t_ms = struct.unpack_from("<fHI", p, 31)
            fw = tuple(p[41:44])
            axis = struct.unpack_from("<3f", p, 44)
            cur = {"id": sid, "n": n, "t0": t0, "data": bytearray(n * 12), "got": 0, "next": 0, "ok": True}
            shots += 1
            print("\nSHOT #%d  proto=%d fw=%d.%d.%d  n=%d t0=%d  %.1f Hz  tMs=%d" % (sid, ver, *fw, n, t0, rate10 / 10.0, t_ms))
            print("  peak shock %.2f g, peak sound %d, bias LSB %s, barrel axis %s" % (
                peak_jerk, peak_mic, tuple(round(x, 1) for x in bias), tuple(round(x, 2) for x in axis)))
        elif t == 0x02 and cur:
            off = struct.unpack_from("<H", f, 2)[0]
            cnt = (len(f) - 4) // 12
            if off != cur["next"]:
                print("  ! chunk at offset %d, expected %d (gap)" % (off, cur["next"]))
                cur["ok"] = False
            cur["data"][off * 12:(off + cnt) * 12] = f[4:4 + cnt * 12]
            cur["next"] = off + cnt
            cur["got"] += cnt
        elif t == 0x03 and cur:
            sid, crc = struct.unpack_from("<HH", f, 2)
            mine = crc16(bytes(cur["data"]))
            good = cur["ok"] and sid == cur["id"] and cur["got"] == cur["n"] and mine == crc
            print("  end: samples %d/%d, board CRC 0x%04X, computed 0x%04X  ->  %s" % (
                cur["got"], cur["n"], crc, mine, "OK" if good else "FAIL"))
            if good:
                shots_ok += 1
                d = cur["data"]
                s = lambda i, k: struct.unpack_from("<h", d, i * 12 + k * 2)[0]
                print("  sample t=0 (index %d): gyro %s, accel %s" % (
                    cur["t0"], tuple(s(cur["t0"], k) for k in range(3)), tuple(s(cur["t0"], k) for k in range(3, 6))))
            cur = None
        elif t == 0x10 and len(f) in (31, 35):          # 31 B = older firmware 0.1.x without uptime
            p = f[2:]
            bat, cal, jerk, mic, gap, live = struct.unpack_from("<BBfHHB", p, 0)
            fw = tuple(p[11:14])
            ram, last = p[14], struct.unpack_from("<H", p, 15)[0]
            axis = struct.unpack_from("<3f", p, 17)
            up = struct.unpack_from("<I", p, 29)[0] if len(f) == 35 else None
            print("\nSTATUS  battery %s, gyro zero %s, barrel axis %s, shock threshold %.2f g, sound threshold %d, gap %d ms, live %d,"
                  " fw %d.%d.%d, shots in RAM %d, last id %d, axis %s, uptime %s" % (
                      "?" if bat == 255 else "%d %%" % bat, "yes" if cal & 1 else "no", "yes" if cal & 2 else "no", jerk, mic, gap,
                      live, *fw, ram, last, tuple(round(x, 2) for x in axis),
                      "? (older firmware)" if up is None else "%d ms" % up))
        elif t == 0x30 and len(f) >= 3:
            print("\nERROR %d: %s" % (f[2], ERRORS.get(f[2], "?")))

    print("\nshots: %d, with a good CRC: %d" % (shots, shots_ok))
    return 0 if shots > 0 and shots_ok == shots and bad == 0 else 1


if __name__ == "__main__":
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(2)
    sys.exit(main(sys.argv[1]))
