# Pipeline: dashcam MP4 to five-topic mcap

End-to-end description of how one XP Robotics dashcam recording becomes one
`.mcap` file carrying five topics. Written for someone who has to change,
debug, or re-run this later.

## The problem

The camera writes a single MP4 holding **two** streams, but the rig has
**five** sensors. Two cameras share one video frame, two microphones share one
audio track, and the IMU is not a stream at all.

```
input.MP4
├── video  3840x1200 HEVC 60 fps ──┬─→ left eye   1920x1200   (columns    0-1920)
│                                  ├─→ right eye  1920x1200   (columns 1920-3840)
│                                  └─→ IMU 600 Hz  (ASCII text inside SEI units)
└── audio  48 kHz PCM s16 stereo ──┬─→ mic-left    (channel 0)
                                   └─→ mic-right   (channel 1)
```

Three streams therefore need three different extraction techniques. Nothing
here is a plain "demux".

## Output

| Topic | Schema | Rate | Lossy? |
|---|---|---|---|
| `/top-left-camera/image-raw` | `foxglove.CompressedVideo` | 60 Hz | yes, re-encoded |
| `/top-right-camera/image-raw` | `foxglove.CompressedVideo` | 60 Hz | yes, re-encoded |
| `/head/imu` | `xphi.Imu` | 600 Hz | no |
| `/mic-left/audio` | `xphi.AudioData` | 48 kHz | no |
| `/mic-right/audio` | `xphi.AudioData` | 48 kHz | no |

---

## Step 1. Probe the source

`ffprobe` reports geometry, frame rate, duration and audio layout. The
converter reads the width here and refuses to continue if it is odd, since a
stereo pair cannot be split down the middle otherwise.

```bash
ffprobe -v error -print_format json -show_streams -show_format input.MP4
```

Expected: one HEVC video stream at 3840x1200, one `pcm_s16le` audio stream at
48 kHz with two channels.

## Step 2. Decode the IMU from the source bitstream

**Do this before touching the video.** The IMU lives inside the video
elementary stream as one SEI NAL unit per frame (`nal_unit_type` 39,
`payload_type` 5, user data unregistered). The payload is plain ASCII:

```
FID-<frame_id>#<frame_ts>#
$<ts>,<gx>,<gy>,<gz>,<ax>,<ay>,<az>,<temp>$
... ten samples per frame, so 600 Hz at 60 fps
```

`../IMU_Extractor/icm_decode.py` scans the file bytewise for the `FID-` marker
rather than parsing the HEVC bitstream, which keeps it working across firmware
and atom-layout changes. All seven sensor fields are signed 16-bit.

Two things this step must produce:

1. every IMU sample, converted to physical units
2. a map from **frame id to device timestamp**, which step 5 uses to stamp video

Scale factors are the ones verified against the data, not the ones
`icm_decode.exe` uses. The `.exe` is wrong on both gyro and accelerometer.

```
gyro  = raw * 0.1220703125 deg/s     (8.192 LSB per deg/s)
accel = raw * 0.9765625 mg           (1024 LSB per g)
temp  = raw * 0.0078125 + 25.0 C
```

The gyro is converted to rad/s when written, because `xphi.Imu` follows ROS
conventions. Temperature has no field in that schema and is dropped; run
`icm_decode.py` directly if you need it.

Note this reads the **original** file. Re-encoding in step 3 destroys the SEI
units, so doing these steps in the wrong order silently loses the IMU.

## Step 3. Split video and audio in one ffmpeg pass

One command, one decode of the source, four outputs.

```bash
ffmpeg -init_hw_device vaapi=va:/dev/dri/renderD128 -filter_hw_device va -i input.MP4 \
  -filter_complex "[0:v]split=2[l0][r0]; \
                   [l0]crop=1920:1200:0:0,format=nv12,hwupload[l]; \
                   [r0]crop=1920:1200:1920:0,format=nv12,hwupload[r]; \
                   [0:a]channelsplit=channel_layout=stereo[a0][a1]" \
  -map "[l]" -c:v h264_vaapi -qp 24 -g 60 -an left.mp4 \
  -map "[r]" -c:v h264_vaapi -qp 24 -g 60 -an right.mp4 \
  -map "[a0]" -f s16le mic_l.raw \
  -map "[a1]" -f s16le mic_r.raw
```

**Video.** Cropping a frame in half forces the encoder to write new frames, so
this is the only lossy step in the whole pipeline. At the default quality the
decoded output differs from the source crops by under one grey level per pixel,
measured as mean absolute difference.

The output is H.264 rather than HEVC because this machine's `hevc_vaapi`
initialises and then fails mid-picture, and NVENC has a driver fault. The
converter probes each render node at startup with a throwaway encode and falls
back to software `libx264` if no hardware encoder works. Hardware runs at
roughly real time for both eyes together.

**Audio.** `channelsplit` copies samples out untouched, so this half is
lossless. Do not assume the channels are redundant. They correlate at about
0.97 but are genuinely different microphones.

**Left and right must not be swapped.** The crop offsets above put columns
0-1920 in the left topic. Verified by decoding frame 0 from each output and
comparing it against both halves of the source frame.

## Step 4. Cut each video into per-frame messages

An encoded file is a continuous bitstream, but every mcap message has to be
exactly one frame. Rather than splitting Annex-B by hand, let the MP4 muxer
mark the frame boundaries and read them back with PyAV:

```python
container = av.open("left.mp4")
stream = container.streams.video[0]
bsf = av.BitStreamFilterContext("h264_mp4toannexb", in_stream=stream)
for packet in container.demux(stream):
    if packet.dts is None:
        continue
    for unit in bsf.filter(packet):
        data = bytes(unit)     # exactly one access unit, Annex-B framed
```

The filter converts the MP4 length-prefixed format into the Annex-B start-code
format that players expect, and parameter sets ride along on keyframes. Units
are sorted by presentation timestamp before use, so frame order survives any
encoder reordering.

## Step 5. Stamp everything on one clock

The camera's real-time clock is never set. Every file claims 2019-05-31, so
`creation_time` and filesystem timestamps are worthless.

Timing comes from the device clock in the IMU records instead:

- **video** frame N takes the `frame_ts` of the IMU record whose frame id is N.
  This tracks the camera's real cadence rather than an assumed 60.000 fps. If a
  frame's SEI record is missing or corrupt, that one frame falls back to a fixed
  interval so the timeline never has a hole.
- **IMU** samples use their own `ts` field, which shares the clock with `frame_ts`.
- **audio** is timed by counting samples, at sample index divided by 48000.

Everything is shifted so the file starts at zero. `--epoch 2026-09-10T09:15:00`
pins that zero to a real instant instead.

## Step 6. Merge and write

The five message streams are generators, each already in time order. They are
merged with `heapq.merge` on the timestamp and written straight out, so memory
stays flat no matter how long the recording is. This matters: a 27-minute clip
carries close to a million IMU messages.

Schemas are registered from the descriptor blobs in `schemas/`, which were
copied verbatim out of an official xphi-ego-dataset recording. That is why the
topic names and schemas match that dataset, and why neither `.proto` files nor
`protoc` are needed. Each file also gets an `xp_robotics` metadata record
noting the source geometry, the codecs, the IMU units and the time base.

Output is written to `<name>.mcap.part` and renamed on success, so an
interrupted run never leaves a half-written file that looks valid.

---

## Running it

```bash
./mp4_to_mcap.py /media/you/CARD/VIDEO/*.MP4          # writes into ./mcap
./mp4_to_mcap.py /media/you/CARD/VIDEO --skip-existing # resume a batch
./verify_mcap.py mcap/                                 # check the results
```

Flags worth knowing: `--qp` (quality, lower is better), `--gop` (keyframe
interval in frames), `--audio-chunk-ms`, `--software` to skip the GPU,
`--epoch` for wall-clock anchoring, `--tmpdir` for scratch space.

Expect roughly real time, so about an hour of footage per hour, dominated by
the encode. Output runs around 2.3 MB per second of footage.

## Verifying

`verify_mcap.py` decodes rather than counts, because message counts only prove
that bytes were written:

- every video topic is run through an H.264 decoder, confirming frame size
- mean IMU acceleration must come out at gravity, 9.807 m/s², which catches
  wrong scale factors
- each microphone is measured separately, and the two are compared to catch a
  split that accidentally duplicated one channel

## Failure modes worth knowing

| Symptom | Cause |
|---|---|
| no IMU found | the video was re-encoded upstream, which strips the SEI units |
| acceleration reads about an eighth of reality | `icm_decode.exe` scale factors |
| `Failed to end picture encode issue: 24` | `hevc_vaapi` on this machine; use H.264 |
| `CUDA_ERROR_UNKNOWN` | NVENC driver fault; use VAAPI or software |
| "Skipped N invalid FID- markers" | harmless, binary data matching the text marker |
| all files dated 2019-05-31 | expected, the camera clock is unset |
