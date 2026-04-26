# Tracker server

Pulls MJPEG from the ESP32-CAM, runs YOLOv8n on the host PC, tracks persons
and cars with simple per-class IoU matching, and writes a snapshot + CSV row
each time an object leaves the frame. A small Flask dashboard shows the live
annotated stream and recent events.

This replaces the older mean-frame-difference motion script: instead of
recording every blob of motion, the server only logs events that YOLO
classifies as `person` or `car`, and it records **how long** each one stayed
in frame.

## Setup

```bash
cd server
python -m venv .venv
# Windows
.venv\Scripts\activate
# macOS / Linux
source .venv/bin/activate

pip install -r requirements.txt
cp config.example.yaml config.yaml
```

Edit `config.yaml`:

- `stream_url`: `http://<esp32-ip>/stream`
  (port **80**, not `:81` like the stock CameraWebServer example)
- Tweak `min_confidence`, `iou_threshold`, `miss_timeout_s` if needed.

## Run

```bash
# from the repo root
python -m server
# or
python server/tracker.py
```

First run downloads `yolov8n.pt` (~6 MB) into the working directory.

Open the dashboard: <http://localhost:5000>

## What gets saved

- `server/snapshots/<timestamp>_<class>_<id>.jpg` - the highest-confidence
  frame from each track.
- `server/events.csv` - one row per closed track:

  ```
  track_id,class,start_iso,end_iso,duration_seconds,snapshot_path,best_confidence
  ```

## Tuning notes

| Setting               | Effect                                                         |
| --------------------- | -------------------------------------------------------------- |
| `min_confidence`      | Raise to drop noisy detections; lower to catch distant objects |
| `iou_threshold`       | Lower if a single moving object spawns multiple track IDs      |
| `miss_timeout_s`      | Higher tolerates brief occlusion, but inflates durations       |
| `min_track_duration_s`| Discards blink-tracks shorter than this                        |

## File layout

```
server/
  tracker.py          # detection + tracking pipeline
  web.py              # Flask routes
  __main__.py         # `python -m server` entry point
  templates/
    index.html        # dashboard UI
  config.example.yaml
  requirements.txt
  snapshots/          # created at runtime, gitignored
  events.csv          # created at runtime, gitignored
```
