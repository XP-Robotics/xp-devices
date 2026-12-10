#!/usr/bin/env python3
"""
mp4_to_mcap.py - turn an XP Robotics dashcam MP4 into a 5-topic .mcap.

The camera records one file holding a side-by-side stereo pair, two
microphones and a 600 Hz IMU. This splits that into the five topics the
xphi-ego-dataset uses:

    /top-left-camera/image-raw    foxglove.CompressedVideo   60 Hz
    /top-right-camera/image-raw   foxglove.CompressedVideo   60 Hz
    /head/imu                     xphi.Imu                  600 Hz
    /mic-left/audio               xphi.AudioData          48 kHz
    /mic-right/audio              xphi.AudioData          48 kHz

WHERE EACH STREAM COMES FROM
----------------------------
video   one 3840x1200 HEVC stream that is really two 1920x1200 eyes side by
        side. Splitting them means cropping, and cropping means re-encoding,
        so each eye is encoded to H.264 (hardware, via VAAPI, when the GPU
        offers it). This is the one lossy step in the conversion.
audio   one 48 kHz stereo PCM stream, one microphone per channel. The
        channels are split apart untouched - the samples are copied, not
        resampled or re-encoded.
imu     ASCII records carried in SEI NAL units inside the *source* video
        bitstream, decoded by ../IMU_Extractor/icm_decode.py. They are read
        from the original file, so the re-encode above cannot disturb them.

TIME BASE
---------
The camera's real-time clock is never set (every file claims 2019-05-31), so
wall-clock metadata is worthless. Timing instead comes from the device clock
carried in the IMU records: each video frame is stamped with the frame_ts of
the IMU record bearing the same frame id, which keeps video and IMU aligned
to the camera's own clock rather than to an assumed 60.000 fps. Files start
at t=0 unless --epoch pins them to a wall-clock instant.
"""

import argparse
import array
import importlib.util
import json
import os
import re
import shutil
import subprocess  # allows python to execute linux commands such as ffmpeg and ffprobe
import sys
import tempfile # create temporary files
import time
from datetime import datetime, timezone

import av # PYAV , which lets python work video streams

from mcap.writer import Writer, CompressionType # is used to create the final .mcap file
from xphi_schemas import Schemas
import calibration_msg as cm

HERE = os.path.dirname(os.path.abspath(__file__))
ICM_DECODE = os.path.join(HERE, "icm_decode.py")

# Topic name 
TOPIC_LEFT = "/top-left-camera/image-raw"
TOPIC_RIGHT = "/top-right-camera/image-raw"
TOPIC_IMU = "/head/imu"
TOPIC_MIC_L = "/mic-left/audio"
TOPIC_MIC_R = "/mic-right/audio"
TOPIC_LEFT_CAL = cm.TOPIC_LEFT_CAL
TOPIC_RIGHT_CAL = cm.TOPIC_RIGHT_CAL

FRAME_LEFT = "top_left_camera"
FRAME_RIGHT = "top_right_camera"
FRAME_IMU = "head_imu"

DEG2RAD = 3.141592653589793 / 180.0
NS = 1_000_000_000


# --------------------------------------------------------------- helpers

def load_icm(): # This function loads your separate 
    """Import icm_decode.py from the sibling IMU_Extractor directory."""
    spec = importlib.util.spec_from_file_location("icm_decode", ICM_DECODE)
    if spec is None or not os.path.exists(ICM_DECODE):
        sys.exit(f"cannot find the IMU decoder at {ICM_DECODE}")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod) # Actually exectue/import it
    return mod


def probe(path): # This functiom is used to find inside this mp4 ffprobe, ffmpeg
    """ffprobe can tell us : 
                width
                height
                codec
                FPS
                duration
                audio sample rate
                audio channels
                """

  
    out = subprocess.run(
        ["ffprobe", "-v", "error", "-print_format", "json",
         "-show_streams", "-show_format", path],
        capture_output=True, text=True, check=True).stdout
    info = json.loads(out)
    v = next((s for s in info["streams"] if s["codec_type"] == "video"), None)
    a = next((s for s in info["streams"] if s["codec_type"] == "audio"), None)
    if v is None:
        raise RuntimeError("no video stream")
    return {
        "width": int(v["width"]),
        "height": int(v["height"]),
        "codec": v["codec_name"],
        "fps": eval_fraction(v.get("r_frame_rate", "60/1")),
        "duration": float(info["format"].get("duration", 0.0)),
        "audio": None if a is None else {
            "sample_rate": int(a["sample_rate"]),
            "channels": int(a["channels"]),
            "codec": a["codec_name"],
        },
    }


def eval_fraction(text):
    num, _, den = text.partition("/")
    return float(num) / float(den or 1)


def vaapi_device(): # This part checks whether your computer has a hardware H.264 encoder

    """First render node whose H.264 encoder actually works, else None."""
    if os.environ.get("MP4_TO_MCAP_NO_VAAPI"):
        return None
    for node in sorted(f for f in os.listdir("/dev/dri") if f.startswith("renderD")):
        dev = f"/dev/dri/{node}"
        r = subprocess.run(
            ["ffmpeg", "-hide_banner", "-loglevel", "error",
             "-init_hw_device", f"vaapi=va:{dev}", "-filter_hw_device", "va",
             "-f", "lavfi", "-i", "testsrc=size=320x240:rate=30:duration=0.2",
             "-vf", "format=nv12,hwupload", "-c:v", "h264_vaapi", "-f", "null", "-"],
            capture_output=True, text=True)
        if r.returncode == 0 and "Error" not in r.stderr:
            return dev
    return None


#                                                                                                  imu

def read_imu(icm, path, quiet=False):
    """Decode every IMU sample into flat typed arrays (a few MB, not dicts).

    Returns (samples, frame_ts) where samples holds one entry per 600 Hz
    reading and frame_ts maps a video frame index to its device timestamp.
    """
    ts = array.array("d")
    gx = array.array("d"); gy = array.array("d"); gz = array.array("d")
    ax = array.array("d"); ay = array.array("d"); az = array.array("d")
    frame_ts = {}

    with open(path, "rb") as fh:
        for s in icm.parse(fh, progress=not quiet):
            ts.append(s["ts"])
            gx.append(s["gyro_x_dps"]); gy.append(s["gyro_y_dps"]); gz.append(s["gyro_z_dps"])
            ax.append(s["acc_x_ms2"]); ay.append(s["acc_y_ms2"]); az.append(s["acc_z_ms2"])
            frame_ts.setdefault(s["fid"], s["frame_ts"]) # This line saves relationship like timestamp

    return {"ts": ts, "gx": gx, "gy": gy, "gz": gz,
            "ax": ax, "ay": ay, "az": az}, frame_ts


# This create timestamps for every video frame 
def frame_times(frame_ts, n_frames, fps):
    """Per-frame device timestamps, indexed by frame number.

    Falls back to a fixed cadence for any frame the IMU never described (a
    dropped or corrupt SEI record), so the timeline never has a hole.
    """
    if not frame_ts:
        return [i / fps for i in range(n_frames)], n_frames

    base = min(frame_ts)
    have = 0
    out = []
    for i in range(n_frames):
        t = frame_ts.get(base + i)
        if t is None:
            t = out[-1] + 1.0 / fps if out else 0.0
        else:
            have += 1
        out.append(t)

    t0 = out[0]
    return [t - t0 for t in out], have


# -------------------------------------------------------------- ffmpeg

def split_streams(src, tmp, geom, qp, gop, device, quiet=False):
    """Crop the stereo pair into two H.264 files and the mics into two PCM files."""
    half = geom["width"] // 2
    h = geom["height"]
    left = os.path.join(tmp, "left.mp4")
    right = os.path.join(tmp, "right.mp4")
    mic_l = os.path.join(tmp, "mic_l.raw")
    mic_r = os.path.join(tmp, "mic_r.raw")

    chains = [
        f"[0:v]split=2[l0][r0]",
        f"[l0]crop={half}:{h}:0:0" + (",format=nv12,hwupload[l]" if device else "[l]"),
        f"[r0]crop={half}:{h}:{half}:0" + (",format=nv12,hwupload[r]" if device else "[r]"),
    ]
    if geom["audio"]:
        chains.append("[0:a]channelsplit=channel_layout=stereo[a0][a1]")

    cmd = ["ffmpeg", "-hide_banner", "-loglevel", "error" if quiet else "warning",
           "-nostdin", "-y"]
    if device:
        cmd += ["-init_hw_device", f"vaapi=va:{device}", "-filter_hw_device", "va"]
    cmd += ["-i", src, "-filter_complex", ";".join(chains)]

    if device:
        venc = ["-c:v", "h264_vaapi", "-qp", str(qp)]
    else:
        venc = ["-c:v", "libx264", "-preset", "veryfast", "-crf", str(qp),
                "-pix_fmt", "yuv420p"]
    for label, path in (("[l]", left), ("[r]", right)):
        cmd += ["-map", label] + venc + ["-g", str(gop), "-an", path]
    if geom["audio"]:
        cmd += ["-map", "[a0]", "-f", "s16le", "-acodec", "pcm_s16le", mic_l,
                "-map", "[a1]", "-f", "s16le", "-acodec", "pcm_s16le", mic_r]

    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError("ffmpeg failed:\n" + r.stderr[-2000:])
    return left, right, (mic_l if geom["audio"] else None), (mic_r if geom["audio"] else None)


def access_units(path):
    """Yield one Annex-B access unit per frame, in presentation order."""
    with av.open(path) as container:
        stream = container.streams.video[0]
        bsf = av.BitStreamFilterContext("h264_mp4toannexb", in_stream=stream)
        pending = []
        for packet in container.demux(stream):
            if packet.dts is None:
                continue
            for out in bsf.filter(packet):
                pending.append((int(out.pts), bytes(out)))
        for out in bsf.filter(None):
            pending.append((int(out.pts), bytes(out)))
    for _, data in sorted(pending, key=lambda x: x[0]):
        yield data


# ------------------------------------------------------- message streams

def video_stream(path, times, make_msg, frame_id, channel_id):
    for i, data in enumerate(access_units(path)):
        if i >= len(times):
            break
        t = times[i]
        msg = make_msg()
        msg.timestamp.FromNanoseconds(int(round(t * NS)))
        msg.frame_id = frame_id
        msg.format = "h264"
        msg.data = data
        yield int(round(t * NS)), channel_id, msg.SerializeToString()


def imu_stream(samples, make_msg, channel_id):
    ts = samples["ts"]
    gx, gy, gz = samples["gx"], samples["gy"], samples["gz"]
    ax, ay, az = samples["ax"], samples["ay"], samples["az"]
    t0 = ts[0] if len(ts) else 0.0
    for i in range(len(ts)):
        t = ts[i] - t0
        ns = int(round(t * NS))
        msg = make_msg()
        msg.header.stamp.sec = ns // NS
        msg.header.stamp.nanosec = ns % NS
        msg.header.frame_id = FRAME_IMU
        # gyro is decoded as deg/s; ROS-shaped schemas carry rad/s
        msg.angular_velocity.x = gx[i] * DEG2RAD
        msg.angular_velocity.y = gy[i] * DEG2RAD
        msg.angular_velocity.z = gz[i] * DEG2RAD
        msg.linear_acceleration.x = ax[i]
        msg.linear_acceleration.y = ay[i]
        msg.linear_acceleration.z = az[i]
        # the sensor reports no attitude; -1 is the ROS "unknown" marker
        msg.orientation_covariance.extend([-1.0] + [0.0] * 8)
        yield ns, channel_id, msg.SerializeToString()


def audio_stream(path, rate, chunk_ms, make_msg, channel_id):
    """Stream one mono PCM file out in fixed-length chunks."""
    frames = max(1, int(rate * chunk_ms / 1000))
    nbytes = frames * 2
    idx = 0
    with open(path, "rb") as fh:
        while True:
            block = fh.read(nbytes)
            if not block:
                return
            ns = int(round(idx / rate * NS))
            msg = make_msg()
            msg.timestamp.FromNanoseconds(ns)
            msg.sample_rate = rate
            msg.channels = 1
            msg.bits_per_sample = 16
            msg.encoding = "pcm_s16le"
            msg.data = block
            msg.frame_count = len(block) // 2
            yield ns, channel_id, msg.SerializeToString()
            idx += len(block) // 2


def merge(streams):
    """Yield (ns, channel, payload) from several sorted streams, in time order."""
    import heapq
    return heapq.merge(*streams, key=lambda x: x[0])


# ------------------------------------------------------------- convert

def convert(src, dst, args, schemas, icm, device):
    name = os.path.basename(src)
    geom = probe(src)
    half = geom["width"] // 2
    print(f"========== {name} ==========")
    print(f"  source: {geom['width']}x{geom['height']} {geom['codec']} "
          f"{geom['fps']:.2f} fps, {geom['duration']:.1f} s"
          + (f", audio {geom['audio']['channels']}ch @ {geom['audio']['sample_rate']} Hz"
             if geom["audio"] else ", no audio"))

    if geom["width"] % 2:
        raise RuntimeError(f"odd frame width {geom['width']}, cannot split in two")

    started = time.time()
    print("  [1/3] decoding IMU from the source bitstream")
    samples, frame_ts = read_imu(icm, src, quiet=args.quiet)
    if not samples["ts"]:
        raise RuntimeError("no IMU records found")

    with tempfile.TemporaryDirectory(dir=args.tmpdir, prefix="mp4_to_mcap_") as tmp:
        print(f"  [2/3] splitting stereo into 2x{half}x{geom['height']} h264"
              + (f" (VAAPI on {device})" if device else " (software x264)"))
        left, right, mic_l, mic_r = split_streams(
            src, tmp, geom, args.qp, args.gop, device, quiet=args.quiet)

        n_frames = int(av.open(left).streams.video[0].frames)
        check_complete(n_frames, frame_ts, geom, args)
        times, matched = frame_times(frame_ts, n_frames, geom["fps"])
        print(f"        {n_frames} frames, {len(samples['ts'])} IMU samples, "
              f"{matched}/{n_frames} frames timed by the device clock")

        print(f"  [3/3] writing {os.path.basename(dst)}")
        counts = write_mcap(dst, src, geom, times, samples, left, right,
                            mic_l, mic_r, args, schemas, half)

    size = os.path.getsize(dst)
    print(f"  -> {dst}  ({size/1e6:.1f} MB, {time.time()-started:.0f} s)")
    for topic, n in counts.items():
        print(f"       {topic:30s} {n:>8d} msgs")
    return counts


def check_complete(n_frames, frame_ts, geom, args):
    """Refuse output that is short of the frames the source promised.

    ffmpeg can exit 0 having encoded only part of its input -- pull the card
    out mid-run and that is exactly what happens. The IMU pass has already
    read the whole file by this point, so its frame count is the honest
    expectation to measure the encode against.
    """
    expected = max(len(frame_ts), int(round(geom["duration"] * geom["fps"])))
    if not expected or n_frames >= expected * args.min_frames:
        return
    short = 100.0 * (1 - n_frames / expected)
    msg = (f"encoded {n_frames} frames but the source holds about {expected} "
           f"({short:.1f}% missing, {n_frames/geom['fps']:.0f}s of "
           f"{geom['duration']:.0f}s) -- the read was cut short, "
           f"check the card is still mounted")
    if args.allow_truncated:
        print(f"  WARNING: {msg}")
        return
    raise RuntimeError(msg)


def write_mcap(dst, src, geom, times, samples, left, right, mic_l, mic_r,
               args, schemas, half):
    video_cls = schemas.cls("foxglove.CompressedVideo")
    imu_cls = schemas.cls("xphi.Imu")
    audio_cls = schemas.cls("xphi.AudioData")

    tmp_dst = dst + ".part"
    with open(tmp_dst, "wb") as fh:
        w = Writer(fh, compression=CompressionType.ZSTD)
        w.start(profile="", library="xp-robotics mp4_to_mcap")

        def channel(topic, msg_name):
            sid = w.register_schema(name=msg_name, encoding="protobuf",
                                    data=schemas.data(msg_name))
            return w.register_channel(topic=topic, message_encoding="protobuf",
                                      schema_id=sid)

        ch_left = channel(TOPIC_LEFT, "foxglove.CompressedVideo")
        ch_right = channel(TOPIC_RIGHT, "foxglove.CompressedVideo")
        ch_imu = channel(TOPIC_IMU, "xphi.Imu")
        ch_mic_l = channel(TOPIC_MIC_L, "xphi.AudioData")
        ch_mic_r = channel(TOPIC_MIC_R, "xphi.AudioData")

        cal = getattr(args, "calibration_data", None)
        ch_cal_l = ch_cal_r = None
        if cal is not None:
            ch_cal_l = channel(TOPIC_LEFT_CAL, cm.CALIB_SCHEMA)
            ch_cal_r = channel(TOPIC_RIGHT_CAL, cm.CALIB_SCHEMA)

        w.add_metadata("xp_robotics", {
            "source_file": os.path.basename(src),
            "source_resolution": f"{geom['width']}x{geom['height']}",
            "eye_resolution": f"{half}x{geom['height']}",
            "source_codec": geom["codec"],
            "video_codec": "h264",
            "video_note": "each eye cropped from the stereo frame and re-encoded",
            "audio_note": "channel 0 = mic-left, channel 1 = mic-right, samples copied",
            "imu_rate_hz": "600",
            "imu_units": "angular_velocity rad/s, linear_acceleration m/s^2",
            "time_base": ("device clock from the IMU records, file starts at 0"
                          if not args.epoch else f"device clock offset to {args.epoch}"),
            "converted_by": "mp4_to_mcap.py",
            "converted_at": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        })

        if cal is not None:
            w.add_metadata("stereo_calibration", cm.provenance(
                cal, args.distortion_model,
                {"calibration_file": os.path.basename(args.calibration),
                 "added_by": "mp4_to_mcap.py"}))

        rate = geom["audio"]["sample_rate"] if geom["audio"] else 48000
        streams = [
            video_stream(left, times, video_cls, FRAME_LEFT, ch_left),
            video_stream(right, times, video_cls, FRAME_RIGHT, ch_right),
            imu_stream(samples, imu_cls, ch_imu),
        ]
        if mic_l and os.path.exists(mic_l):
            streams.append(audio_stream(mic_l, rate, args.audio_chunk_ms, audio_cls, ch_mic_l))
        if mic_r and os.path.exists(mic_r):
            streams.append(audio_stream(mic_r, rate, args.audio_chunk_ms, audio_cls, ch_mic_r))
        if cal is not None:
            span_ns = int(round((times[-1] if len(times) else 0.0) * NS))
            streams.append(cm.stream(
                schemas.cls(cm.CALIB_SCHEMA), cal, args.distortion_model,
                ch_cal_l, ch_cal_r, 0, span_ns, args.calibration_rate))

        offset = 0
        if args.epoch:
            offset = int(datetime.fromisoformat(args.epoch)
                         .replace(tzinfo=timezone.utc).timestamp() * NS)

        names = {ch_left: TOPIC_LEFT, ch_right: TOPIC_RIGHT, ch_imu: TOPIC_IMU,
                 ch_mic_l: TOPIC_MIC_L, ch_mic_r: TOPIC_MIC_R}
        if cal is not None:
            names[ch_cal_l] = TOPIC_LEFT_CAL
            names[ch_cal_r] = TOPIC_RIGHT_CAL
        counts = {t: 0 for t in names.values()}
        for ns, ch, payload in merge(streams):
            t = ns + offset
            w.add_message(channel_id=ch, log_time=t, publish_time=t, data=payload)
            counts[names[ch]] += 1
        w.finish()

    os.replace(tmp_dst, dst)
    return counts


# ---------------------------------------------------------------- main

def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("inputs", nargs="+", help="MP4 file(s), or a directory of them")
    ap.add_argument("-o", "--outdir", default=os.path.join(HERE, "mcap"),
                    help="where the .mcap files go (default: ./mcap)")
    ap.add_argument("--qp", type=int, default=24,
                    help="encoder quality, lower is better (default 24)")
    ap.add_argument("--gop", type=int, default=60,
                    help="keyframe interval in frames (default 60, i.e. 1 s)")
    ap.add_argument("--audio-chunk-ms", type=int, default=100,
                    help="audio samples per message (default 100 ms)")
    ap.add_argument("--epoch", default=None,
                    help="anchor t=0 to this UTC instant, e.g. 2026-09-10T12:00:00")
    ap.add_argument("--tmpdir", default=None, help="scratch space for the split streams")
    ap.add_argument("--skip-existing", action="store_true",
                    help="leave alone any input whose .mcap already exists")
    ap.add_argument("--software", action="store_true", help="force software encoding")
    ap.add_argument("--min-frames", type=float, default=0.99,
                    help="fraction of the expected frames that must be encoded "
                         "before the output is accepted (default 0.99)")
    ap.add_argument("--allow-truncated", action="store_true",
                    help="write the mcap anyway when frames are missing")
    ap.add_argument("--calibration", default=None,
                    help="stereo_calibration.json to embed as foxglove.CameraCalibration "
                         "on /top-{left,right}-camera/calibration")
    ap.add_argument("--calibration-rate", type=float, default=1.0,
                    help="calibration messages per second (0 = once at the start)")
    ap.add_argument("--distortion-model", default=None,
                    help="override the model string written into the calibration")
    ap.add_argument("--force-calibration", action="store_true",
                    help="embed a calibration that failed its own validation")
    ap.add_argument("-q", "--quiet", action="store_true", help="no progress output")
    args = ap.parse_args()

    files = []
    for item in args.inputs:
        if os.path.isdir(item):
            files += [os.path.join(item, f) for f in sorted(os.listdir(item))
                      if f.lower().endswith((".mp4", ".mov"))]
        else:
            files.append(item)
    if not files:
        sys.exit("no input files")

    # Load and validate the calibration before any conversion starts, so a bad
    # file fails in a second rather than after an hour of encoding.
    args.calibration_data = None
    if args.calibration:
        args.calibration_data = cm.load(args.calibration,
                                        require_valid=not args.force_calibration)
        args.distortion_model = (args.distortion_model
                                 or args.calibration_data["distortion_model"])
        c = args.calibration_data
        print(f"calibration {os.path.basename(args.calibration)}: "
              f"{c['image_width']}x{c['image_height']} per eye, "
              f"model '{args.distortion_model}', "
              f"baseline {c['stereo']['baseline_m']*1000:.2f} mm")
        note = cm.model_note(args.distortion_model)
        if note:
            print("  " + note.replace("\n", "\n  "))

    os.makedirs(args.outdir, exist_ok=True)
    schemas = Schemas()
    icm = load_icm()
    device = None if args.software else vaapi_device()
    if not device and not args.software:
        print("no working VAAPI encoder found, falling back to software x264")

    rc = 0
    for src in files:
        base = os.path.splitext(os.path.basename(src))[0]
        dst = os.path.join(args.outdir, base + ".mcap")
        if args.skip_existing and os.path.exists(dst):
            print(f"========== {os.path.basename(src)} ==========")
            print(f"  skipped, {dst} already exists")
            continue
        try:
            convert(src, dst, args, schemas, icm, device)
        except Exception as exc:
            print(f"  FAILED: {exc}", file=sys.stderr)
            if os.path.exists(dst + ".part"):
                os.remove(dst + ".part")
            rc = 1
    return rc


if __name__ == "__main__":
    sys.exit(main())
