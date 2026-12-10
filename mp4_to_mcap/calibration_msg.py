#!/usr/bin/env python3
"""Build foxglove.CameraCalibration messages from a stereo_calibration.json.

Shared by mp4_to_mcap.py, which embeds calibration while converting, and by
add_calibration_to_mcap.py, which adds it to a file that already exists. One
copy so the two paths cannot drift apart.
"""

import json

CALIB_SCHEMA = "foxglove.CameraCalibration"
TOPIC_LEFT_CAL = "/top-left-camera/calibration"
TOPIC_RIGHT_CAL = "/top-right-camera/calibration"
NS = 1_000_000_000

EXPECTED = {"camera_matrix": 9, "rectification_matrix": 9, "projection_matrix": 12}


def load(path, require_valid=True):
    """Read the calibration JSON, refusing one that failed its own validation."""
    with open(path) as fh:
        cal = json.load(fh)
    validation = cal.get("validation", {})
    if require_valid and not validation.get("passed", False):
        failed = [k for k, v in validation.get("checks", {}).items() if not v]
        raise SystemExit(
            "this calibration did not pass validation: "
            + ", ".join(failed or ["no validation block"])
            + "\nFix it, or pass --force to use it anyway.")
    for eye in ("left", "right"):
        for key, want in EXPECTED.items():
            got = len(flat(cal[eye][key]))
            if got != want:
                raise SystemExit(f"{eye} {key} holds {got} values, expected {want}")
    return cal


def flat(rows):
    """Row-major flatten, whatever nesting the JSON used."""
    out = []
    for r in rows:
        if isinstance(r, (list, tuple)):
            out.extend(float(v) for v in r)
        else:
            out.append(float(r))
    return out


def build(cls, cal, eye, distortion_model, stamp_ns):
    """One CameraCalibration message for one eye at one timestamp."""
    side = cal[eye]
    msg = cls()
    msg.timestamp.seconds = stamp_ns // NS
    msg.timestamp.nanos = stamp_ns % NS
    msg.frame_id = side["frame_id"]
    msg.width = int(cal["image_width"])
    msg.height = int(cal["image_height"])
    msg.distortion_model = distortion_model
    msg.D.extend(flat(side["distortion_coefficients"]))
    msg.K.extend(flat(side["camera_matrix"]))
    msg.R.extend(flat(side["rectification_matrix"]))
    msg.P.extend(flat(side["projection_matrix"]))
    return msg


def stamps(t0_ns, t1_ns, rate_hz):
    """Timestamps to emit calibration at.

    Repeated rather than written once: a viewer that seeks into the middle of
    a recording only keeps messages near the playhead, so a lone message at
    t=0 is invisible. Two messages per second cost a few hundred bytes.
    """
    if rate_hz <= 0:
        return [t0_ns]
    step = max(1, int(NS / rate_hz))
    return list(range(t0_ns, max(t1_ns, t0_ns) + 1, step)) or [t0_ns]


def stream(cls, cal, model, ch_left, ch_right, t0_ns, t1_ns, rate_hz):
    """(ns, channel_id, payload) tuples, ordered, for merging into a writer."""
    for ns in stamps(t0_ns, t1_ns, rate_hz):
        for eye, channel in (("left", ch_left), ("right", ch_right)):
            yield ns, channel, build(cls, cal, eye, model, ns).SerializeToString()


def provenance(cal, model, extra=None):
    """Metadata record describing where a calibration came from."""
    rec = {
        "calibration_date": str(cal.get("calibration_date", "")),
        "distortion_model": model,
        "rotation_applied": str(cal.get("rotation_applied", "none")),
        "baseline_m": f"{cal['stereo']['baseline_m']:.6f}",
        "image_size": f"{cal['image_width']}x{cal['image_height']}",
        "target_type": str(cal.get("target_type", "")),
        "epipolar_rms_px": str(cal.get("reprojection_error", {})
                               .get("epipolar_rms_px", "")),
        "validation_passed": str(cal.get("validation", {}).get("passed", False)),
    }
    rec.update(extra or {})
    return rec


def model_note(model):
    """The caveat worth printing when the fisheye model string is used."""
    if model != "kannala_brandt":
        return None
    return ("note: 'kannala_brandt' is the honest name for the OpenCV fisheye model\n"
            "      these numbers came from. Which model strings Foxglove's own\n"
            "      undistortion supports could not be confirmed from the installed\n"
            "      package, so if its Image panel will not undistort, try\n"
            "      --distortion-model plumb_bob and treat that rendering as\n"
            "      approximate. The stored numbers are identical either way, and\n"
            "      your own tools should read stereo_calibration.json.")
