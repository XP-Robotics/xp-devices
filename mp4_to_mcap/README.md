# mp4_to_mcap

Turns an XP Robotics dashcam MP4 into a five-topic `.mcap`.

The camera writes one file that hides four sensors inside two streams: a
side-by-side stereo pair packed into a single 3840x1200 video, two microphones
packed into one stereo PCM track, and a 600 Hz IMU hidden inside the video
bitstream. This pulls them apart into separate topics.

For the full extraction pipeline, step by step, see [PIPELINE.md](PIPELINE.md).

## Topics

| Topic | Schema | Rate | Contents |
|---|---|---|---|
| `/top-left-camera/image-raw` | `foxglove.CompressedVideo` | 60 Hz | left eye, 1920x1200 H.264 |
| `/top-right-camera/image-raw` | `foxglove.CompressedVideo` | 60 Hz | right eye, 1920x1200 H.264 |
| `/head/imu` | `xphi.Imu` | 600 Hz | rad/s and m/s² |
| `/mic-left/audio` | `xphi.AudioData` | 48 kHz | channel 0, mono `pcm_s16le` |
| `/mic-right/audio` | `xphi.AudioData` | 48 kHz | channel 1, mono `pcm_s16le` |

Topic names and schemas match the xphi-ego-dataset recordings, so these files
open in the same tooling. The descriptor blobs in `schemas/` were copied
verbatim out of an official recording, which is why `protoc` is not needed.

## Usage

```
./mp4_to_mcap.py /media/you/CARD/VIDEO/*.MP4       # writes into ./mcap
./mp4_to_mcap.py /media/you/CARD/VIDEO -o ~/somewhere --skip-existing
./verify_mcap.py mcap/                             # decode and sanity-check
```

Useful flags: `--qp` (encoder quality, lower is better, default 24), `--gop`
(keyframe interval, default 60 frames), `--audio-chunk-ms` (default 100),
`--software` (skip the GPU), `--epoch` (see Timing below).

## How each stream is recovered

**Video.** The two eyes share one frame, so separating them means cropping,
and cropping means re-encoding. Each eye is encoded to H.264 using the Intel
GPU through VAAPI, which runs at roughly real time. This is the only lossy
step: at the default quality the decoded frames differ from the source crops
by under one grey level on average.

The GPU's HEVC encoder reports success and then fails mid-picture on this
machine, so H.264 is used rather than matching the source codec. `mp4_to_mcap`
probes the render nodes at startup and falls back to software x264 if no
working hardware encoder is found.

**Audio.** The stereo track is one microphone per channel. The channels are
split apart and the samples copied through unchanged, so this step is lossless.
Do not assume the channels are redundant: they are correlated but distinct.

**IMU.** The samples live in SEI NAL units inside the *source* video bitstream,
decoded by `../IMU_Extractor/icm_decode.py`. They are read from the original
file, so re-encoding the video cannot disturb them. The gyro is decoded as
deg/s and converted to rad/s here, because the schema follows ROS conventions.
The sensor reports no attitude, so `orientation_covariance[0]` is set to -1,
the ROS marker for unknown.

Temperature is decoded but has nowhere to go in `xphi.Imu`. Use
`icm_decode.py` directly if you need it.

## Timing

The camera's real-time clock is never set, so every file claims to have been
recorded on 2019-05-31 and the file timestamps are worthless.

Timing comes instead from the device clock carried in the IMU records. Each
video frame is stamped with the `frame_ts` of the IMU record bearing the same
frame id, so video and IMU stay aligned to the camera's own clock rather than
to an assumed 60.000 fps. Files start at t=0. Pass `--epoch 2026-09-10T09:15:00`
to pin that zero to a real instant.

## Checking the output

`verify_mcap.py` decodes rather than counts: it runs the video topics through
an H.264 decoder to confirm frame size, checks that mean IMU acceleration
comes out at gravity, and measures each microphone separately. A file that
passes has been shown to hold real, decodable data on all five topics.
