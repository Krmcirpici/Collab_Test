"""Flask web dashboard for the ESP32-CAM tracker."""

from __future__ import annotations

import csv
import time
from pathlib import Path

from flask import Flask, Response, jsonify, render_template, send_from_directory


def _build_app(shared, tracker, save_dir: Path, events_csv: Path) -> Flask:
    app = Flask(__name__)

    @app.route("/")
    def index():
        return render_template("index.html")

    @app.route("/video")
    def video():
        return Response(
            _mjpeg_generator(shared),
            mimetype="multipart/x-mixed-replace; boundary=frame",
        )

    @app.route("/state.json")
    def state():
        with shared.lock:
            return jsonify({"active_tracks": list(shared.active_tracks)})

    @app.route("/events.json")
    def events():
        rows = _read_recent_events(events_csv, limit=200)
        return jsonify({"events": rows})

    @app.route("/snapshots/<path:fname>")
    def snapshots(fname):
        return send_from_directory(save_dir, fname)

    return app


def _mjpeg_generator(shared):
    boundary = b"--frame\r\n"
    while True:
        with shared.lock:
            jpg = shared.latest_jpg
        if jpg is None:
            time.sleep(0.05)
            continue
        yield (
            boundary
            + b"Content-Type: image/jpeg\r\nContent-Length: "
            + str(len(jpg)).encode()
            + b"\r\n\r\n"
            + jpg
            + b"\r\n"
        )
        time.sleep(0.04)  # ~25 fps cap to the browser


def _read_recent_events(path: Path, limit: int) -> list[dict]:
    if not path.exists():
        return []
    with path.open(newline="") as f:
        reader = csv.DictReader(f)
        rows = list(reader)
    rows.reverse()  # newest first
    return rows[:limit]


def serve(*, shared, tracker, save_dir: Path, events_csv: Path,
          host: str, port: int) -> None:
    app = _build_app(shared, tracker, save_dir, events_csv)
    app.run(host=host, port=port, threaded=True, debug=False, use_reloader=False)
