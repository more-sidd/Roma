# roma_cam: wrist camera firmware (Seeed XIAO ESP32S3 Sense)

The board sends the OV2640 picture **down its USB-C cable** to the laptop, which `arm_ui.py` shows on the **Camera** tab. Wi-Fi is optional and off by default.

USB is the default because the cable is needed for power anyway, and the ESP32-S3 can only join **2.4 GHz** Wi-Fi. A 5 GHz-only network is invisible to it. Over USB it gives about **28 fps at 640×480**.

## Flash it

From this folder's parent (the repo root), with the Arduino IDE installed:

```powershell
& "C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe" compile -b "esp32:esp32:XIAO_ESP32S3:PSRAM=opi" -u -p COM9 firmware/roma_cam
```

Or in the Arduino IDE: install **esp32 by Espressif** (3.x) in Boards Manager, pick board `XIAO_ESP32S3`, set **Tools → PSRAM: OPI PSRAM**, open `roma_cam/roma_cam.ino` and upload. Without PSRAM the board falls back to 320×240.

`config.h` is optional. Without it you get USB only, at VGA. Copy `config.example.h` to `config.h` to change the start-up size, quality or flips, or to turn on Wi-Fi. `config.h` is gitignored.

Close the Arduino Serial Monitor before starting the panel: only one program can open the port.

## Connect it to the panel

Put `usb://auto` on the Camera tab and press **Connect** (it's remembered in `calibration/camera.json`), or start the panel with it:

```powershell
python arm_ui.py --cam usb://auto
```

`usb://auto` picks the first serial port with Espressif's USB vendor ID (303A). `usb://COM9` names one. **Find camera** lists USB boards first, then scans the Wi-Fi subnet.

## USB protocol

The host sends text lines. The board answers with binary packets.

| Host → board | Meaning |
|---|---|
| `go` | Stream for the next 3 s. The panel sends it every second, so the board stops by itself when nobody is reading. |
| `stop` | Stop streaming |
| `status` | Send one status packet |
| `set VAR VAL` | Change a setting (names below). Answered with `ok VAR` or `err VAR`. |
| `reboot` | Restart the board |

Board → host: `RCAM` + one type byte + uint32 length (little-endian) + payload. Type `F` = one JPEG, `S` = status JSON (every 2 s while streaming), `R` = reply text. Boot messages are plain text between packets, and the reader skips them.

The panel opens the port with DTR and RTS low, because on the ESP32-S3 those lines reset the chip or put it in its bootloader.

## Settings

`framesize`, `quality`, `vflip`, `hmirror`, `brightness`, `contrast`, `saturation`, `gainceiling`, `awb`, `aec`, `agc`. Changes from the panel last until the board restarts; set `CAM_FRAMESIZE`, `CAM_QUALITY`, `CAM_VFLIP` and `CAM_HMIRROR` in `config.h` to keep them.

Frame size numbers follow esp32-camera in esp32 core 3.x: 1 QQVGA, 6 QVGA 320×240, 9 HVGA, **10 VGA 640×480**, 11 SVGA, 12 XGA, 13 HD 1280×720, 15 UXGA. Older guides use different numbers.

## Wi-Fi (optional)

Set `#define CAM_WIFI 1` and your 2.4 GHz network's `WIFI_SSID` / `WIFI_PASS` in `config.h`. The board joins in the background and keeps retrying, while USB keeps working. When it joins, it prints `Wi-Fi stream: http://IP:81/stream`; use that address in the panel.

| Port | Path | What |
|---|---|---|
| 80 | `/` | Small status page that refreshes a still |
| 80 | `/status` | JSON: link, ip, rssi, framesize, quality, fps, frames, uptime, heap, psram, camera_ok |
| 80 | `/still` | One JPEG |
| 80 | `/control?var=X&val=N` | Same settings as above |
| 80 | `/reboot` | Restart the board |
| 81 | `/stream` | MJPEG, boundary `romaframe`; one viewer at a time |

## Status LED (orange, next to USB)

| Pattern | Meaning |
|---|---|
| Solid | Streaming (USB or Wi-Fi) |
| Slow blink | Idle, ready |
| Fast blink | Joining Wi-Fi (only with `CAM_WIFI 1`) |
| Double blink | Camera failed to start: check the ribbon and its latch |
