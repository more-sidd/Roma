"""Wrist camera for the SO-101 panel: a XIAO ESP32S3 Sense, over USB or Wi-Fi.

arm_ui.py keeps one Camera object. It holds a single connection to the board and
re-serves the frames to everything else: a serial port can only be opened once,
and the ESP32's little HTTP server only handles one stream client at a time.
With the proxy, the panel, a snapshot and (later) LeRobot can all read the same
frames.

Sources:
  usb://auto, usb://COM9      the board on a USB cable (firmware/roma_cam, default)
  http://IP:81/stream         the board on Wi-Fi (firmware built with CAM_WIFI 1)
  sim://camera                a fake picture drawn from the simulated arm

  cam = Camera()
  cam.connect("usb://auto")
  seq, jpeg = cam.latest()        # newest frame, or (0, None)
  seq, jpeg = cam.wait(seq, 5)    # block until a newer one arrives

Nothing here touches the servo bus, so a camera fault can never move the arm.
The real camera needs only the standard library. The simulated one needs numpy and
opencv (or Pillow); without them it reports an error instead of frames.
"""
import json
import socket
import threading
import time
import urllib.error
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

SOI, EOI = b"\xff\xd8", b"\xff\xd9"     # JPEG start/end markers
MAX_BUF = 4 << 20                       # drop the read buffer if a frame never ends
STALE_S = 3.0                           # no frame for this long = the link is dead
READ_TIMEOUT = 6.0
BACKOFF = (0.5, 1.0, 2.0, 4.0, 5.0)

DEFAULT_URL = "usb://auto"
USB_VID = 0x303A                 # Espressif: the XIAO's built-in USB serial
USB_MAGIC = b"RCAM"              # packet: RCAM + type (F/S/R) + uint32 LE length + payload
USB_MAX = {b"F": 1 << 20, b"S": 4096, b"R": 256}
USB_SILENT_S = 5.0               # port open but no frame for this long = start over
SIM_URL = "sim://camera"        # the fake camera; works with or without --sim
CONF = Path(__file__).with_name("calibration") / "camera.json"
SIM_CONF = Path(__file__).with_name("calibration") / "sim" / "camera.json"
CAPTURES = Path(__file__).with_name("captures")

# Frame sizes the OV2640 offers, numbered as esp32-camera's framesize_t (esp32 core 3.x).
FRAMESIZES = {1: "QQVGA 160x120", 3: "QCIF 176x144", 4: "HQVGA 240x176", 6: "QVGA 320x240",
              8: "CIF 400x296", 9: "HVGA 480x320", 10: "VGA 640x480", 11: "SVGA 800x600",
              12: "XGA 1024x768", 13: "HD 1280x720", 14: "SXGA 1280x1024", 15: "UXGA 1600x1200"}


def control_url(stream_url, path="/status"):
    """The board serves the stream on one port and everything else on the port below it
    (81 and 80 on the real board)."""
    from urllib.parse import urlsplit
    u = urlsplit(stream_url if "://" in stream_url else "http://" + stream_url)
    port = (u.port or 81) - 1
    return f"http://{u.hostname}{'' if port == 80 else ':' + str(port)}{path}"


class Camera:
    def __init__(self, sim=False, arm=None):
        self.sim, self.arm = sim, arm
        self.url = ""
        self.want = False               # the user asked for the stream
        self.phase = "idle"             # idle | connecting | live | error
        self.error = None
        self.frame, self.seq, self.frame_at = None, 0, 0.0
        self.fps, self.kbps, self.frames, self.bytes_in = 0.0, 0.0, 0, 0
        self.width, self.height = 0, 0
        self.board = None               # last /status JSON from the board
        self.board_at = 0.0
        self.last_snapshot = None
        self.discovering, self.found = False, []
        self.port = None                # the COM port in use, for usb://
        self._ser, self._ser_lock = None, threading.Lock()
        self._reply, self._reply_cv = None, threading.Condition()
        self.cv = threading.Condition()
        self._sim_cam = None
        self._gen = self._run_gen = 0       # bumped by connect(); a reader stops when it changes
        from recorder import Recorder
        self.recorder = Recorder(self, arm, CAPTURES / "sim" if sim else CAPTURES)
        self._load()
        threading.Thread(target=self._loop, daemon=True).start()
        threading.Thread(target=self._status_loop, daemon=True).start()

    # ------------------------------------------------------------ settings --
    def _conf_file(self):
        return SIM_CONF if self.sim else CONF

    def _load(self):
        p = self._conf_file()
        try:
            d = json.loads(p.read_text())
            self.url = d.get("url", "")
            if d.get("auto") and self.url:
                self.want = True
        except (OSError, ValueError):
            self.url = ""
        if self.sim and not self.url:
            self.url = SIM_URL

    def _save(self):
        p = self._conf_file()
        try:
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_text(json.dumps({"url": self.url, "auto": self.want}, indent=2))
        except OSError as e:
            print("camera: could not save settings:", e)

    # ------------------------------------------------------------ commands --
    def connect(self, url=None):
        url = (url or self.url or DEFAULT_URL).strip()
        if not url:
            raise ValueError("give the camera's address: usb://auto, or http://IP:81/stream for Wi-Fi")
        if url.lower() in ("usb", "auto"):
            url = "usb://auto"
        elif url.upper().startswith("COM") or url.startswith("/dev/"):
            url = "usb://" + url
        elif "://" not in url:
            url = "http://" + url
        if not (url.startswith("http://") or url.startswith("usb://") or url.startswith(SIM_URL)):
            raise ValueError("the camera address should start with usb:// or http://")
        if url != self.url:
            self.recorder.stop()            # a recording belongs to one source
        self.url, self.want, self.error = url, True, None
        self._gen += 1                      # the reader thread drops the old source
        self.phase = "connecting"
        self._save()
        return {"url": self.url}

    def disconnect(self):
        self.recorder.stop()                # a recording ends with the stream
        self.want = False
        self.phase = "idle"
        self._save()
        with self.cv:
            self.cv.notify_all()

    def snapshot(self):
        seq, jpg = self.latest()
        if not jpg:
            raise ValueError("no frame to save yet")
        CAPTURES.mkdir(exist_ok=True)
        p = CAPTURES / time.strftime("cam_%Y%m%d_%H%M%S.jpg")
        p.write_bytes(jpg)
        self.last_snapshot = {"path": str(p), "at": time.time(), "bytes": len(jpg)}
        return {"saved": str(p)}

    def is_sim(self):
        return self.url.startswith(SIM_URL)

    def is_usb(self):
        return self.url.startswith("usb://")

    def control(self, var, val):
        """Forward a sensor setting to the board (framesize, quality, vflip, ...)."""
        if self.is_sim():
            raise ValueError("the simulated camera has no settings")
        if not self.url:
            raise ValueError("not connected to a camera")
        if self.is_usb():
            reply = self._usb_ask(f"set {var} {int(val)}")
            if not reply.startswith("ok"):
                raise ValueError(f"the camera refused that setting ({reply})")
            return {"var": var, "val": val}
        u = control_url(self.url, f"/control?var={var}&val={int(val)}")
        try:
            with urllib.request.urlopen(u, timeout=4) as r:
                r.read()
        except (urllib.error.URLError, OSError) as e:
            raise ValueError(f"the camera refused that setting: {e}") from e
        self.board_at = 0.0                 # force a fresh /status read
        return {"var": var, "val": val}

    def reboot(self):
        if not self.url:
            raise ValueError("not connected to a camera")
        if self.is_usb():
            self._usb_send("reboot")
            return {"rebooting": True}
        try:
            with urllib.request.urlopen(control_url(self.url, "/reboot"), timeout=4) as r:
                r.read()
        except (urllib.error.URLError, OSError):
            pass                            # it reboots mid-reply, so a broken read is normal
        return {"rebooting": True}

    # ----------------------------------------------------------- the frames --
    def latest(self):
        with self.cv:
            return self.seq, self.frame

    def wait(self, last_seq, timeout=5.0):
        """Block until a frame newer than last_seq arrives. Returns (seq, jpeg) or (seq, None)."""
        end = time.time() + timeout
        with self.cv:
            while self.seq <= last_seq and self.want:
                if not self.cv.wait(max(0.0, end - time.time())):
                    return self.seq, None
            return self.seq, self.frame

    def _push(self, jpg):
        if not self.want:
            return                          # disconnected: drop what was still in the pipe
        now = time.time()
        with self.cv:
            if self.frame_at:
                dt = now - self.frame_at
                if dt > 0:
                    f = 1 / dt
                    self.fps = f if not self.fps else 0.85 * self.fps + 0.15 * f
            self.frame, self.frame_at = jpg, now
            self.seq += 1
            self.frames += 1
            self.bytes_in += len(jpg)
            self.phase = "live"
            self.error = None
            if self.seq % 15 == 0:
                self.width, self.height = jpeg_size(jpg)
            self.cv.notify_all()
        self.recorder.on_frame(jpg, now)    # outside the lock: it writes to disk

    # ------------------------------------------------------------ the loop --
    def _loop(self):
        tries = 0
        while True:
            if not self.want:
                self.phase = "idle"
                time.sleep(0.2)
                tries = 0
                continue
            try:
                self.phase = "connecting"
                self._run_gen = self._gen
                if self.is_sim():
                    self._run_sim()
                elif self.is_usb():
                    self._run_usb()
                else:
                    self._run_stream()
                tries = 0
            except Exception as e:                      # noqa: BLE001 - never die
                self.error = f"{type(e).__name__}: {e}"
                self.phase = "error"
                wait = BACKOFF[min(tries, len(BACKOFF) - 1)]
                tries += 1
                for _ in range(int(wait * 10)):         # stay responsive to disconnect()
                    if not self.want:
                        break
                    time.sleep(0.1)

    def _run_stream(self):
        req = urllib.request.Request(self.url, headers={"User-Agent": "roma-arm-panel"})
        with urllib.request.urlopen(req, timeout=READ_TIMEOUT) as resp:
            if resp.status != 200:
                raise OSError(f"the camera answered HTTP {resp.status}")
            ctype = resp.headers.get("Content-Type", "")
            if "multipart" not in ctype and "image" not in ctype:
                raise OSError(f"that URL is not an MJPEG stream (Content-Type: {ctype or 'none'})")
            buf = b""
            while self._alive():
                chunk = resp.read(8192)
                if not chunk:
                    raise OSError("the camera closed the stream")
                buf += chunk
                buf = self._drain(buf)
                if len(buf) > MAX_BUF:
                    buf = b""               # never found an end marker; start over

    def _drain(self, buf):
        """Pull every whole JPEG out of buf. Markers are unambiguous in baseline JPEG."""
        while True:
            start = buf.find(SOI)
            if start < 0:
                return buf[-1:]             # keep one byte: SOI may straddle two reads
            end = buf.find(EOI, start + 2)
            if end < 0:
                return buf[start:]
            self._push(buf[start:end + 2])
            buf = buf[end + 2:]

    # ------------------------------------------------------------------ USB --
    def _run_usb(self):
        import serial                       # pyserial, already needed for the arm
        port = self.url[len("usb://"):] or "auto"
        if port == "auto":
            port = find_usb_camera()
            if not port:
                raise OSError("no XIAO camera on USB. Is the cable in? (looking for USB vendor 303A)")
        self.port = port
        ser = serial.Serial()
        ser.port, ser.baudrate, ser.timeout = port, 115200, 0.2
        ser.dtr = ser.rts = False           # the ESP32-S3 resets or enters its bootloader on these lines
        try:
            ser.open()
        except serial.SerialException as e:
            if "denied" in str(e).lower() or "busy" in str(e).lower():
                raise OSError(f"{port} is busy: close the Arduino Serial Monitor or anything else using it") from e
            raise
        with self._ser_lock:
            self._ser = ser
        try:
            buf, last_go, last_frame = b"", 0.0, time.time()
            while self._alive():
                now = time.time()
                if now - last_go > 1.0:     # the board streams for 3 s after each "go"
                    self._usb_send("go")
                    last_go = now
                chunk = ser.read(ser.in_waiting or 1)
                if chunk:
                    buf, got = self._usb_parse(buf + chunk)
                    if got:
                        last_frame = now
                elif now - last_frame > USB_SILENT_S:
                    raise OSError(f"no pictures from the camera on {port} for {USB_SILENT_S:.0f} s")
                if len(buf) > MAX_BUF:
                    buf = b""
            self._usb_send("stop")
        finally:
            with self._ser_lock:
                self._ser = None
            try:
                ser.close()
            except Exception:                           # noqa: BLE001
                pass

    def _usb_parse(self, buf):
        """Take every whole packet out of buf. Returns (rest, got_a_frame)."""
        got = False
        while True:
            i = buf.find(USB_MAGIC)
            if i < 0:
                return buf[-3:], got        # text (boot messages) or a magic split over reads
            buf = buf[i:]
            if len(buf) < 9:
                return buf, got
            kind, n = buf[4:5], int.from_bytes(buf[5:9], "little")
            if kind not in USB_MAX or n > USB_MAX[kind]:
                buf = buf[4:]               # "RCAM" inside other data: skip it
                continue
            if len(buf) < 9 + n:
                return buf, got
            body, buf = buf[9:9 + n], buf[9 + n:]
            if kind == b"F":
                if body[:2] == SOI and EOI in body[-64:]:
                    self._push(body)        # a damaged frame is just dropped
                    got = True
            elif kind == b"S":
                try:
                    self.board = json.loads(body.decode())
                    self.board_at = time.time()
                except ValueError:
                    pass
            else:
                with self._reply_cv:
                    self._reply = body.decode(errors="replace")
                    self._reply_cv.notify_all()

    def _usb_send(self, line):
        with self._ser_lock:
            if self._ser is None:
                raise ValueError("the camera is not connected over USB yet")
            self._ser.write(line.encode() + b"\n")

    def _usb_ask(self, line, timeout=2.0):
        with self._reply_cv:
            self._reply = None
        self._usb_send(line)
        end = time.time() + timeout
        with self._reply_cv:
            while self._reply is None:
                left = end - time.time()
                if left <= 0:
                    raise ValueError("the camera did not answer")
                self._reply_cv.wait(left)
            return self._reply

    def _run_sim(self):
        if self._sim_cam is None:
            self._sim_cam = SimCamera(self.arm)
        for jpg in self._sim_cam.frames(self._alive):
            self._push(jpg)
        if self._alive():
            raise OSError("simulated camera stopped")

    def _alive(self):
        """The reader should keep going: still wanted, and connect() hasn't picked a new source."""
        return self.want and self._gen == self._run_gen

    def _status_loop(self):
        """Poll the board's /status every 2 s, so the panel can show rssi, heap and so on."""
        while True:
            time.sleep(2.0)
            if not (self.want and self.url) or self.is_sim() or self.is_usb():
                continue                    # USB: the board sends its status in the stream
            try:
                with urllib.request.urlopen(control_url(self.url), timeout=3) as r:
                    self.board = json.loads(r.read().decode())
                    self.board_at = time.time()
            except Exception:                           # noqa: BLE001 - status is optional
                if time.time() - self.board_at > 10:
                    self.board = None

    # ------------------------------------------------------------ discovery --
    def discover(self):
        """Look for the camera on USB, then probe this subnet for its /status. User-initiated."""
        if self.discovering:
            return {"scanning": True}
        self.discovering = True
        self.found = [{"ip": f"USB {p}", "url": f"usb://{p}", "name": "XIAO camera"}
                      for p in usb_camera_ports()]
        threading.Thread(target=self._scan, daemon=True).start()
        return {"scanning": True}

    def _scan(self):
        try:
            base = local_subnet()
            if not base:
                if not self.found:
                    self.found = [{"error": "no camera on USB, and could not work out this machine's LAN address"}]
                return
            def probe(n):
                ip = f"{base}.{n}"
                try:
                    with urllib.request.urlopen(f"http://{ip}/status", timeout=0.6) as r:
                        d = json.loads(r.read().decode())
                    if "framesize" in d:
                        return {"ip": ip, "url": f"http://{ip}:81/stream", **d}
                except Exception:                       # noqa: BLE001 - most hosts aren't it
                    return None
            with ThreadPoolExecutor(max_workers=64) as ex:
                self.found = self.found + [f for f in ex.map(probe, range(1, 255)) if f]
        finally:
            self.discovering = False

    # ---------------------------------------------------------------- state --
    def state(self):
        age = time.time() - self.frame_at if self.frame_at else None
        live = self.phase == "live" and age is not None and age < STALE_S
        return {
            "url": self.url, "want": self.want, "sim": self.is_sim(), "sim_url": SIM_URL,
            "usb": self.is_usb(), "port": self.port if self.is_usb() else None,
            "phase": "stale" if (self.want and self.phase == "live" and not live) else self.phase,
            "live": live, "error": self.error, "seq": self.seq,
            "fps": round(self.fps, 1) if live else 0.0,
            "age": round(age, 2) if age is not None else None,
            "frames": self.frames, "mb_in": round(self.bytes_in / 1e6, 2),
            "width": self.width, "height": self.height,
            "board": self.board, "framesizes": FRAMESIZES,
            "snapshot": self.last_snapshot,
            "discovering": self.discovering, "found": self.found,
            "recording": self.recorder.state(),
            "default_url": DEFAULT_URL,
        }


def jpeg_size(jpg):
    """Width and height from the JPEG's SOF marker, without decoding the image."""
    i = 2
    try:
        while i < len(jpg) - 9:
            if jpg[i] != 0xFF:
                i += 1
                continue
            m = jpg[i + 1]
            if 0xC0 <= m <= 0xCF and m not in (0xC4, 0xC8, 0xCC):
                return int.from_bytes(jpg[i + 7:i + 9], "big"), int.from_bytes(jpg[i + 5:i + 7], "big")
            i += 2 + int.from_bytes(jpg[i + 2:i + 4], "big")
    except (IndexError, ValueError):
        pass
    return 0, 0


def usb_camera_ports():
    """Serial ports that look like the XIAO (Espressif's USB vendor ID)."""
    try:
        from serial.tools import list_ports
    except ImportError:
        return []
    return sorted(p.device for p in list_ports.comports() if p.vid == USB_VID)


def find_usb_camera():
    ports = usb_camera_ports()
    return ports[0] if ports else None


def local_subnet():
    """The first three octets of this machine's LAN address, e.g. '192.168.1'."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("8.8.8.8", 80))          # no packet is sent; this just picks the route
        return s.getsockname()[0].rsplit(".", 1)[0]
    except OSError:
        return None
    finally:
        s.close()


class SimCamera:
    """A fake wrist camera, so the Camera tab can be used with no hardware.

    Draws a workbench seen from the gripper: the view swings with shoulder_pan,
    rises with shoulder_lift and the jaws close with the gripper, so moving the
    simulated arm visibly changes the picture.
    """
    SIZE = (480, 640)

    def __init__(self, arm=None, fps=15):
        self.arm, self.dt = arm, 1.0 / fps
        self.n = 0
        try:
            import cv2
            import numpy as np
            self.cv2, self.np = cv2, np
        except ImportError:
            self.cv2 = self.np = None

    def _angle(self, i, default=0.0):
        try:
            m = self.arm.motors[i]
            return (m["pos"] - 2047) / (4096 / 360) if m["pos"] is not None else default
        except (AttributeError, KeyError, TypeError):
            return default

    def frames(self, keep_going):
        if self.cv2 is None:
            yield from self._pil_frames(keep_going)
            return
        cv2, np = self.cv2, self.np
        h, w = self.SIZE
        while keep_going():
            t0 = time.time()
            self.n += 1
            pan, lift, grip = self._angle(6), self._angle(5), self._angle(1)
            img = np.zeros((h, w, 3), np.uint8)
            # bench: a horizon that tilts with the shoulder and slides with the base
            horizon = int(h * 0.45 - lift * 1.6)
            cv2.rectangle(img, (0, 0), (w, max(0, horizon)), (82, 64, 48), -1)      # wall
            cv2.rectangle(img, (0, max(0, horizon)), (w, h), (120, 128, 136), -1)   # bench top
            off = int(-pan * 6)
            for k in range(-2, 8):                                                   # bench planks
                x = (k * 110 + off) % (w + 220) - 110
                cv2.line(img, (x, max(0, horizon)), (x - 40, h), (104, 112, 120), 2)
            # a block on the bench, the thing you would be reaching for
            bx = int(w / 2 + pan * 7)
            by = horizon + 70
            cv2.rectangle(img, (bx - 46, by - 40), (bx + 46, by + 40), (54, 88, 190), -1)
            cv2.rectangle(img, (bx - 46, by - 40), (bx + 46, by + 40), (30, 50, 120), 3)
            # gripper jaws in the near field
            jaw = int(40 + max(0.0, grip) * 1.5)
            cv2.rectangle(img, (w // 2 - jaw - 26, h - 120), (w // 2 - jaw, h), (40, 40, 44), -1)
            cv2.rectangle(img, (w // 2 + jaw, h - 120), (w // 2 + jaw + 26, h), (40, 40, 44), -1)
            # HUD
            cv2.putText(img, "SIMULATED CAMERA - not your arm", (12, 26),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (120, 120, 255), 2)
            cv2.putText(img, time.strftime("%H:%M:%S") + f"  frame {self.n}", (12, h - 16),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (235, 235, 235), 1)
            cv2.putText(img, f"pan {pan:+.0f} lift {lift:+.0f} grip {grip:+.0f}", (12, 50),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (210, 210, 210), 1)
            ok, enc = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if ok:
                yield enc.tobytes()
            time.sleep(max(0.0, self.dt - (time.time() - t0)))


    def _pil_frames(self, keep_going):
        """Plain fallback when opencv is missing: a grey card with a clock, via Pillow."""
        try:
            import io
            from PIL import Image, ImageDraw
        except ImportError as e:
            raise OSError("the simulated camera needs opencv-python or Pillow installed") from e
        h, w = self.SIZE
        while keep_going():
            self.n += 1
            img = Image.new("RGB", (w, h), (90, 96, 104))
            d = ImageDraw.Draw(img)
            d.text((12, 12), "SIMULATED CAMERA - not your arm", fill=(255, 140, 140))
            d.text((12, h - 24), time.strftime("%H:%M:%S") + f"  frame {self.n}", fill=(235, 235, 235))
            out = io.BytesIO()
            img.save(out, "JPEG", quality=80)
            yield out.getvalue()
            time.sleep(self.dt)
