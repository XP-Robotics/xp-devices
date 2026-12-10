#!/usr/bin/env python3
"""
Extract ICM IMU data embedded in XP Robotics dashcam MP4/MOV files.

Cross-platform replacement for icm_decode.exe (which does not work on these
files -- see WHERE THE DATA LIVES below).

WHERE THE DATA LIVES
--------------------
NOT in the `udta` atom. In these recordings `udta` is 19 bytes total and holds
only the ASCII string "ha-s1-0001" (the camera model); it never held IMU data.

The IMU rides inside the H.265 video elementary stream, as one SEI NAL unit
per video frame:

    [4-byte NAL length] 4e 01        nal_unit_type 39 = PREFIX_SEI_NUT
    05                               SEI payload_type 5 = user_data_unregistered
    ff.. <n>                         payload size
    01 02 03 04 05 06 07 08          16-byte UUID
    09 10 11 12 13 14 15 16
    FID-<frame_id>#<frame_ts>#       then 10 samples of
    $<ts>,<gx>,<gy>,<gz>,<ax>,<ay>,<az>,<temp>$\n

600 Hz (10 samples per 60 fps frame). All seven sensor fields are signed int16.

Because the payload is plain ASCII with a fixed marker, this scans the file
bytewise for the marker rather than parsing the HEVC bitstream -- that keeps it
working regardless of firmware or atom layout.
"""

import argparse
import csv
import os
import re
import sys

# Sensitivities verified against the data itself, not taken from the exe:
#   accel - |a| averages 1023.1 LSB over the whole clip => 1 g = 1024 LSB.
#   gyro  - integrating the gyro and comparing the predicted gravity direction
#           against the measured one converges on 8.192 LSB/dps as the
#           integration horizon grows (2.34 deg over 2 s, vs 15.56 deg using
#           the exe's constant).
# icm_decode.exe gets both wrong: it applies 1/32.768 to the gyro (4x too
# small) and 1/8.192 to the accel (8x too small). Its accel constant is in
# fact the correct *gyro* constant, so the two look to have been swapped and
# the accel one then left wrong. Use --exe-compat to reproduce its numbers.
GYRO_SCALE = 0.1220703125     # dps per LSB  (8.192 LSB/dps)
ACCEL_SCALE = 0.9765625       # mg per LSB   (1024 LSB/g)
TEMP_SCALE = 0.0078125        # degC per LSB
TEMP_OFFSET = 25.0

EXE_GYRO_SCALE = 0.030517578125
EXE_ACCEL_SCALE = 0.1220703125

G_MSS = 9.80665               # m/s^2 per g
SAMPLES_PER_FRAME = 10

CHUNK = 8 << 20               # stream in 8 MB chunks; never loads whole file

FRAME_RE = re.compile(rb"FID-(\d{1,10})#(\d{1,6}\.\d{1,9})#")
SAMPLE_RE = re.compile(
    rb"\$(\d{1,6}\.\d{1,9}),"
    rb"(-?\d{1,6}),(-?\d{1,6}),(-?\d{1,6}),"
    rb"(-?\d{1,6}),(-?\d{1,6}),(-?\d{1,6}),"
    rb"(-?\d{1,6})\$"
)


def s16(v):
    """Reinterpret a parsed integer as signed 16-bit (the exe reads %hd)."""
    v &= 0xFFFF
    return v - 0x10000 if v >= 0x8000 else v


def _records(block, fid, frame_ts, gyro_scale, accel_scale):
    for idx, r in enumerate(SAMPLE_RE.findall(block)):
        gx, gy, gz, ax, ay, az, temp = (s16(int(v)) for v in r[1:])
        yield {
            "fid": fid,
            "frame_ts": frame_ts,
            "sample_idx": idx,
            "ts": float(r[0]),
            "gyro_x_dps": gx * gyro_scale,
            "gyro_y_dps": gy * gyro_scale,
            "gyro_z_dps": gz * gyro_scale,
            "acc_x_ms2": ax * accel_scale / 1000.0 * G_MSS,
            "acc_y_ms2": ay * accel_scale / 1000.0 * G_MSS,
            "acc_z_ms2": az * accel_scale / 1000.0 * G_MSS,
            "temp_c": temp * TEMP_SCALE + TEMP_OFFSET,
            "raw_gx": gx, "raw_gy": gy, "raw_gz": gz,
            "raw_ax": ax, "raw_ay": ay, "raw_az": az,
            "raw_temp": temp,
        }


def parse(fh, gyro_scale=GYRO_SCALE, accel_scale=ACCEL_SCALE, progress=False):
    """Stream `fh` and yield one dict per IMU sample, in file order.

    A record runs from its FID- marker to the next one, so the last marker in
    each chunk is carried over rather than parsed against a truncated block.
    """
    total = os.fstat(fh.fileno()).st_size
    carry = b""
    done = 0
    skipped = 0
    pending = None            # (fid, frame_ts, bytes-so-far) spanning chunks

    while True:
        chunk = fh.read(CHUNK)
        if not chunk:
            break
        done += len(chunk)
        if progress and total:
            pct = 100.0 * done / total
            print(f"\r  Scanning: {done >> 20} / {total >> 20} MB ({pct:.1f}%)",
                  end="", file=sys.stderr)

        buf = carry + chunk
        marks = list(FRAME_RE.finditer(buf))

        if not marks:
            if pending is not None:
                pending = (pending[0], pending[1], pending[2] + buf)
            carry = buf[-4096:]
            continue

        for i, m in enumerate(marks):
            if i == 0 and pending is not None:
                fid, fts, head = pending
                yield from _records(head + buf[:m.start()], fid, fts,
                                    gyro_scale, accel_scale)
                pending = None
            if i + 1 < len(marks):
                block = buf[m.start():marks[i + 1].start()]
                n = 0
                for s in _records(block, int(m.group(1)), float(m.group(2)),
                                  gyro_scale, accel_scale):
                    n += 1
                    yield s
                if n == 0:
                    skipped += 1

        last = marks[-1]
        pending = (int(last.group(1)), float(last.group(2)), buf[last.start():])
        carry = b""

    if pending is not None:
        fid, fts, head = pending
        n = 0
        for s in _records(head, fid, fts, gyro_scale, accel_scale):
            n += 1
            yield s
        if n == 0:
            skipped += 1

    if progress:
        print(file=sys.stderr)
    if skipped:
        print(f"  Skipped {skipped} invalid FID- markers "
              f"(binary data false matches)", file=sys.stderr)


def check(samples):
    """Report the same anomaly classes icm_decode.exe looks for."""
    counts = {"DUP": 0, "SHORT": 0, "JUMP": 0, "FTS": 0, "STS": 0, "TSR": 0}
    frames = {}
    for s in samples:
        frames.setdefault(s["fid"], []).append(s)

    order = sorted(frames)
    for i, fid in enumerate(order):
        n = len(frames[fid])
        if n > SAMPLES_PER_FRAME:
            counts["DUP"] += 1
        elif n < SAMPLES_PER_FRAME:
            counts["SHORT"] += 1
        if i:
            prev = order[i - 1]
            if fid - prev > 1:
                counts["JUMP"] += 1
            dt = (frames[fid][0]["frame_ts"] - frames[prev][0]["frame_ts"]) * 1000
            if abs(dt - 1000 / 60) > 1.0:
                counts["FTS"] += 1
        ts = [s["ts"] for s in frames[fid]]
        for a, b in zip(ts, ts[1:]):
            if b < a:
                counts["TSR"] += 1
            elif abs((b - a) * 1000 - 1.6667) > 0.5:
                counts["STS"] += 1
    return len(frames), counts


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("files", nargs="+", help="MP4/MOV file(s) to process")
    ap.add_argument("-o", "--outdir", help="output directory (default: alongside input)")
    ap.add_argument("--skip-existing", action="store_true",
                    help="skip files whose output .csv already exists")
    ap.add_argument("--exe-compat", action="store_true",
                    help="use icm_decode.exe's (incorrect) scale factors")
    ap.add_argument("-q", "--quiet", action="store_true", help="no progress output")
    args = ap.parse_args()

    gs, as_ = GYRO_SCALE, ACCEL_SCALE
    if args.exe_compat:
        gs, as_ = EXE_GYRO_SCALE, EXE_ACCEL_SCALE
        print("Using icm_decode.exe scale factors (gyro 4x low, accel 8x low)")

    rc = 0
    for path in args.files:
        base = os.path.splitext(os.path.basename(path))[0]
        outdir = args.outdir or os.path.dirname(os.path.abspath(path))
        os.makedirs(outdir, exist_ok=True)
        out = os.path.join(outdir, base + "_imu.csv")

        if args.skip_existing and os.path.exists(out):
            print(f"  Skipped (output already exists): {out}")
            continue

        print(f"========== {os.path.basename(path)} ==========")
        with open(path, "rb") as fh:
            samples = list(parse(fh, gs, as_, progress=not args.quiet))

        if not samples:
            print(f"  No IMU data found in {path}", file=sys.stderr)
            rc = 1
            continue

        with open(out, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(samples[0]))
            w.writeheader()
            w.writerows(samples)

        nfid, counts = check(samples)
        print(f"  Total unique FIDs: {nfid}, Total samples: {len(samples)}")
        print("  Anomalies: " + " ".join(f"{k}={v}" for k, v in counts.items()))
        print(f"  -> {out}")
    return rc


if __name__ == "__main__":
    sys.exit(main())
