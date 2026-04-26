# ESP32-CAM tracker firmware

Streams MJPEG over WiFi so the Python server in `../../server/` can run YOLO
on the host PC. The board does no inference.

## Hardware

- AI-Thinker ESP32-CAM (OV2640).
- USB-to-TTL adapter (3.3V logic) wired as:
  - USB 5V  -> ESP32-CAM `5V`
  - USB GND -> ESP32-CAM `GND`
  - USB TX  -> ESP32-CAM `U0R` (RX)
  - USB RX  -> ESP32-CAM `U0T` (TX)
- **Flash mode wiring**: connect `IO0` to `GND` before powering on.

## Arduino IDE setup

1. Install the **ESP32 by Espressif Systems** board package
   (Boards Manager). Tested with v2.x.
2. Tools menu:
   - Board: **AI Thinker ESP32-CAM**
   - Partition Scheme: **Huge APP (3MB No OTA / 1MB SPIFFS)**
   - Upload Speed: **115200**
3. Open `esp32_cam_tracker.ino` and edit at the top:
   ```cpp
   static const char* WIFI_SSID     = "YOUR_WIFI_SSID";
   static const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";
   ```
4. Tie `IO0` to `GND`, press **RESET**, then click **Upload**.
5. After upload completes, disconnect `IO0` from `GND` and press **RESET**.
6. Open Serial Monitor at **115200 baud**. You should see:
   ```
   Camera ready! Use http://192.168.x.y/stream
   ```
7. Open that URL in a browser to confirm the live MJPEG works before
   running the server.

## Endpoints

| Path       | What                                               |
| ---------- | -------------------------------------------------- |
| `/`        | Tiny HTML status page                              |
| `/stream`  | `multipart/x-mixed-replace` MJPEG stream           |
| `/capture` | Single JPEG snapshot                               |

## Tuning

In `esp32_cam_tracker.ino` -> `init_camera()`:

- `frame_size = FRAMESIZE_VGA` (640x480). Drop to `FRAMESIZE_QVGA`
  (320x240) if WiFi bandwidth is low.
- `jpeg_quality = 12`. Lower number = better quality but bigger frames
  (10..20 is a reasonable range).
