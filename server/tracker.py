"""ESP32-CAM person/car tracker.

Pulls MJPEG frames from the ESP32-CAM, runs YOLOv8 on the host PC, tracks
detections across frames with simple IoU matching, and writes a snapshot
plus a CSV row each time an object leaves the frame.

Run as `python -m server` (preferred) or `python server/tracker.py`.
"""

from __future__ import annotations

import csv
import itertools
import logging
import os
import threading
import time
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Optional

import cv2
import numpy as np

LOG = logging.getLogger("tracker")

CSV_HEADER = [
    "track_id",
    "class",
    "start_iso",
    "end_iso",
    "duration_seconds",
    "snapshot_path",
    "best_confidence",
]


# --- detection -------------------------------------------------------------

@dataclass
class Detection:
    cls: str
    conf: float
    box: tuple[float, float, float, float]  # x1, y1, x2, y2


class Detector:
    """Thin wrapper around Ultralytics YOLO filtered to the configured classes."""

    def __init__(self, model_path: str, classes: list[str], min_conf: float):
        from ultralytics import YOLO  # imported lazily so --help is fast

        self.model = YOLO(model_path)
        self.min_conf = min_conf
        names = self.model.names  # dict[int, str]
        wanted = set(classes)
        self.allowed_ids = {i for i, n in names.items() if n in wanted}
        missing = wanted - {names[i] for i in self.allowed_ids}
        if missing:
            raise ValueError(
                f"Model {model_path} doesn't know classes {missing}. "
                f"Known: {sorted(names.values())}"
            )
        self.id_to_name = {i: names[i] for i in self.allowed_ids}

    def __call__(self, frame_bgr: np.ndarray) -> list[Detection]:
        results = self.model.predict(
            frame_bgr,
            verbose=False,
            classes=list(self.allowed_ids),
            conf=self.min_conf,
        )
        out: list[Detection] = []
        if not results:
            return out
        r = results[0]
        if r.boxes is None:
            return out
        for box in r.boxes:
            cls_id = int(box.cls.item())
            if cls_id not in self.id_to_name:
                continue
            conf = float(box.conf.item())
            x1, y1, x2, y2 = (float(v) for v in box.xyxy[0].tolist())
            out.append(Detection(self.id_to_name[cls_id], conf, (x1, y1, x2, y2)))
        return out


# --- tracking --------------------------------------------------------------

def _iou(a: tuple[float, float, float, float],
         b: tuple[float, float, float, float]) -> float:
    ax1, ay1, ax2, ay2 = a
    bx1, by1, bx2, by2 = b
    ix1, iy1 = max(ax1, bx1), max(ay1, by1)
    ix2, iy2 = min(ax2, bx2), min(ay2, by2)
    iw, ih = max(0.0, ix2 - ix1), max(0.0, iy2 - iy1)
    inter = iw * ih
    if inter <= 0:
        return 0.0
    area_a = max(0.0, ax2 - ax1) * max(0.0, ay2 - ay1)
    area_b = max(0.0, bx2 - bx1) * max(0.0, by2 - by1)
    union = area_a + area_b - inter
    return inter / union if union > 0 else 0.0


@dataclass
class Track:
    id: int
    cls: str
    start_ts: float
    last_seen_ts: float
    last_box: tuple[float, float, float, float]
    best_conf: float
    best_frame_jpg: bytes  # encoded JPEG of the best frame seen so far


@dataclass
class ClosedEvent:
    track_id: int
    cls: str
    start_iso: str
    end_iso: str
    duration_s: float
    snapshot_path: str
    best_confidence: float


class Tracker:
    """IoU-greedy multi-object tracker that writes events on track close."""

    def __init__(
        self,
        save_dir: Path,
        events_csv: Path,
        iou_threshold: float = 0.3,
        miss_timeout_s: float = 1.5,
        min_track_duration_s: float = 0.5,
    ):
        self.save_dir = save_dir
        self.events_csv = events_csv
        self.iou_threshold = iou_threshold
        self.miss_timeout_s = miss_timeout_s
        self.min_track_duration_s = min_track_duration_s
        self._next_id = itertools.count(1)
        self._tracks: list[Track] = []
        self._on_event_listeners: list = []
        self.save_dir.mkdir(parents=True, exist_ok=True)
        if not self.events_csv.exists():
            with self.events_csv.open("w", newline="") as f:
                csv.writer(f).writerow(CSV_HEADER)

    @property
    def active(self) -> list[Track]:
        return list(self._tracks)

    def on_event(self, callback) -> None:
        self._on_event_listeners.append(callback)

    def update(self, dets: list[Detection], frame_bgr: np.ndarray, ts: float) -> None:
        # 1. greedy IoU matching (per class)
        candidates = []
        for ti, t in enumerate(self._tracks):
            for di, d in enumerate(dets):
                if d.cls != t.cls:
                    continue
                iou = _iou(t.last_box, d.box)
                if iou >= self.iou_threshold:
                    candidates.append((iou, ti, di))
        candidates.sort(reverse=True)
        used_t, used_d = set(), set()
        for iou, ti, di in candidates:
            if ti in used_t or di in used_d:
                continue
            self._merge(self._tracks[ti], dets[di], frame_bgr, ts)
            used_t.add(ti)
            used_d.add(di)

        # 2. unmatched detections become new tracks
        for di, d in enumerate(dets):
            if di in used_d:
                continue
            jpg = _encode_jpeg(frame_bgr)
            self._tracks.append(
                Track(
                    id=next(self._next_id),
                    cls=d.cls,
                    start_ts=ts,
                    last_seen_ts=ts,
                    last_box=d.box,
                    best_conf=d.conf,
                    best_frame_jpg=jpg,
                )
            )

        # 3. close stale tracks
        keep: list[Track] = []
        for t in self._tracks:
            if ts - t.last_seen_ts > self.miss_timeout_s:
                self._close_track(t)
            else:
                keep.append(t)
        self._tracks = keep

    def flush(self) -> None:
        for t in self._tracks:
            self._close_track(t)
        self._tracks.clear()

    # --- internals ---------------------------------------------------------

    def _merge(self, t: Track, d: Detection, frame_bgr: np.ndarray, ts: float) -> None:
        t.last_seen_ts = ts
        t.last_box = d.box
        if d.conf > t.best_conf:
            t.best_conf = d.conf
            t.best_frame_jpg = _encode_jpeg(frame_bgr)

    def _close_track(self, t: Track) -> None:
        duration = t.last_seen_ts - t.start_ts
        if duration < self.min_track_duration_s:
            LOG.info("dropping blink track id=%d cls=%s (%.2fs)", t.id, t.cls, duration)
            return
        start_iso = _iso(t.start_ts)
        end_iso = _iso(t.last_seen_ts)
        fname = f"{_safe_iso(t.start_ts)}_{t.cls}_{t.id}.jpg"
        snapshot_path = self.save_dir / fname
        snapshot_path.write_bytes(t.best_frame_jpg)
        with self.events_csv.open("a", newline="") as f:
            csv.writer(f).writerow(
                [
                    t.id,
                    t.cls,
                    start_iso,
                    end_iso,
                    f"{duration:.3f}",
                    fname,
                    f"{t.best_conf:.3f}",
                ]
            )
        LOG.info(
            "closed track id=%d cls=%s duration=%.2fs -> %s",
            t.id,
            t.cls,
            duration,
            fname,
        )
        evt = ClosedEvent(
            track_id=t.id,
            cls=t.cls,
            start_iso=start_iso,
            end_iso=end_iso,
            duration_s=duration,
            snapshot_path=fname,
            best_confidence=t.best_conf,
        )
        for cb in self._on_event_listeners:
            try:
                cb(evt)
            except Exception:
                LOG.exception("event listener raised")


def _encode_jpeg(frame_bgr: np.ndarray, quality: int = 90) -> bytes:
    ok, buf = cv2.imencode(".jpg", frame_bgr, [cv2.IMWRITE_JPEG_QUALITY, quality])
    if not ok:
        raise RuntimeError("cv2.imencode failed")
    return buf.tobytes()


def _iso(ts: float) -> str:
    return datetime.fromtimestamp(ts, tz=timezone.utc).isoformat(timespec="milliseconds")


def _safe_iso(ts: float) -> str:
    # Filename-safe: 2026-04-26T12-34-56-789Z
    return (
        datetime.fromtimestamp(ts, tz=timezone.utc)
        .strftime("%Y-%m-%dT%H-%M-%S-") + f"{int((ts % 1) * 1000):03d}Z"
    )


# --- capture loop ----------------------------------------------------------

@dataclass
class SharedState:
    """Annotated frame + active-track snapshot shared with the web layer."""

    latest_jpg: Optional[bytes] = None
    active_tracks: list[dict] = field(default_factory=list)
    lock: threading.Lock = field(default_factory=threading.Lock)


def _draw_overlay(frame: np.ndarray, tracks: list[Track], now: float) -> None:
    for t in tracks:
        x1, y1, x2, y2 = (int(v) for v in t.last_box)
        color = (0, 255, 0) if t.cls == "person" else (0, 165, 255)
        cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
        elapsed = now - t.start_ts
        label = f"{t.cls} #{t.id} {elapsed:.1f}s"
        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
        cv2.rectangle(frame, (x1, y1 - th - 6), (x1 + tw + 4, y1), color, -1)
        cv2.putText(
            frame,
            label,
            (x1 + 2, y1 - 4),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (0, 0, 0),
            1,
            cv2.LINE_AA,
        )


def capture_loop(
    stream_url: str,
    detector: Detector,
    tracker: Tracker,
    shared: SharedState,
    stop: threading.Event,
) -> None:
    cap: Optional[cv2.VideoCapture] = None
    backoff = 1.0
    while not stop.is_set():
        if cap is None or not cap.isOpened():
            LOG.info("opening stream %s", stream_url)
            cap = cv2.VideoCapture(stream_url)
            if not cap.isOpened():
                LOG.warning("stream open failed; retrying in %.1fs", backoff)
                time.sleep(backoff)
                backoff = min(backoff * 2, 16.0)
                continue
            backoff = 1.0

        ok, frame = cap.read()
        if not ok or frame is None:
            LOG.warning("stream read failed; reconnecting")
            cap.release()
            cap = None
            continue

        ts = time.time()
        try:
            dets = detector(frame)
        except Exception:
            LOG.exception("detector failed; skipping frame")
            dets = []
        tracker.update(dets, frame, ts)

        annotated = frame.copy()
        _draw_overlay(annotated, tracker.active, ts)
        jpg = _encode_jpeg(annotated, quality=80)
        active_summary = [
            {
                "id": t.id,
                "cls": t.cls,
                "elapsed_s": round(ts - t.start_ts, 2),
            }
            for t in tracker.active
        ]
        with shared.lock:
            shared.latest_jpg = jpg
            shared.active_tracks = active_summary

    if cap is not None:
        cap.release()
    tracker.flush()


# --- entry point -----------------------------------------------------------

def _resolve(base: Path, p: str) -> Path:
    pp = Path(p)
    return pp if pp.is_absolute() else (base / pp)


def run(config_path: Path) -> None:
    import yaml

    cfg = yaml.safe_load(config_path.read_text())
    base = config_path.parent
    save_dir = _resolve(base, cfg.get("save_dir", "snapshots"))
    events_csv = _resolve(base, cfg.get("events_csv", "events.csv"))

    detector = Detector(
        model_path=cfg.get("model", "yolov8n.pt"),
        classes=cfg.get("classes", ["person", "car"]),
        min_conf=float(cfg.get("min_confidence", 0.4)),
    )
    tracker = Tracker(
        save_dir=save_dir,
        events_csv=events_csv,
        iou_threshold=float(cfg.get("iou_threshold", 0.3)),
        miss_timeout_s=float(cfg.get("miss_timeout_s", 1.5)),
        min_track_duration_s=float(cfg.get("min_track_duration_s", 0.5)),
    )

    shared = SharedState()
    stop = threading.Event()
    t = threading.Thread(
        target=capture_loop,
        args=(cfg["stream_url"], detector, tracker, shared, stop),
        daemon=True,
    )
    t.start()

    from .web import serve  # local import keeps tracker.py importable standalone

    try:
        serve(
            shared=shared,
            tracker=tracker,
            save_dir=save_dir,
            events_csv=events_csv,
            host=cfg.get("web_host", "0.0.0.0"),
            port=int(cfg.get("web_port", 5000)),
        )
    finally:
        stop.set()
        t.join(timeout=5.0)


def main() -> None:
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
    )
    here = Path(__file__).resolve().parent
    cfg = here / "config.yaml"
    if not cfg.exists():
        cfg_example = here / "config.example.yaml"
        raise SystemExit(
            f"Missing {cfg}. Copy {cfg_example.name} to config.yaml and edit it."
        )
    run(cfg)


if __name__ == "__main__":
    main()
