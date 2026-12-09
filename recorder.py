"""Record the wrist camera and the arm's joints together, frame by frame.

Each recording is a folder in captures/ (captures/sim/ in --sim):

  rec_20261208_223015/
    video.avi      the camera's JPEG frames exactly as received (MJPEG in AVI, no
                   re-encoding). Plays in VLC and most players. A long recording
                   continues in video_002.avi, ... at about 1 GB (the AVI 1.0 limit).
    joints.csv     one row per video frame: frame number, time, which video part,
                   then for every joint its position, goal, load and torque.
    meta.json      start/stop, frame count, fps, frame size, the joint map, the motor
                   calibration in effect, and the camera's settings.

Row N of joints.csv belongs to frame N, so the video and the joints never drift apart
even though the camera's frame rate wobbles. The joint values are the panel's latest
poll (about 30 Hz), so they can lag the picture by up to ~35 ms.

Recording only reads: nothing here sends anything to the motors.
"""
import csv
import json
import struct
import threading
import time
from pathlib import Path

SPLIT_BYTES = 1_000_000_000          # start a new AVI part before the 1 GB AVI 1.0 limit
STEPS_PER_DEG = 4096 / 360
CENTER = 2047


class AviWriter:
    """Minimal MJPEG AVI writer: each JPEG becomes one '00dc' chunk, plus an idx1 index.
    The header is written with placeholders and patched on close, when the real frame
    count and average frame rate are known."""

    def __init__(self, path, width, height):
        self.path, self.w, self.h = Path(path), width or 640, height or 480
        self.f = open(self.path, "wb")
        self.index, self.max_chunk, self.t0, self.t1 = [], 0, None, None
        f = self.f
        f.write(b"RIFF\0\0\0\0AVI ")
        f.write(b"LIST" + struct.pack("<I", 192) + b"hdrl")
        f.write(b"avih" + struct.pack("<I", 56))
        self.avih = f.tell()
        f.write(struct.pack("<14I", 40000, 0, 0, 0x10, 0, 0, 1, 0, self.w, self.h, 0, 0, 0, 0))
        f.write(b"LIST" + struct.pack("<I", 116) + b"strl")
        f.write(b"strh" + struct.pack("<I", 56))
        self.strh = f.tell()
        f.write(b"vidsMJPG" + struct.pack("<IHHIIIIIIII4h", 0, 0, 0, 0, 1000, 25000, 0, 0, 0,
                                          0xFFFFFFFF, 0, 0, 0, self.w, self.h))
        f.write(b"strf" + struct.pack("<I", 40))
        f.write(struct.pack("<IiiHHIIiiII", 40, self.w, self.h, 1, 24,
                            int.from_bytes(b"MJPG", "little"), self.w * self.h * 3, 0, 0, 0, 0))
        f.write(b"LIST\0\0\0\0movi")
        self.movi = f.tell() - 4                # idx1 offsets count from the 'movi' tag

    @property
    def size(self):
        return self.f.tell()

    def add(self, jpg, t):
        self.t0 = self.t0 or t
        self.t1 = t
        off = self.f.tell() - self.movi
        self.f.write(b"00dc" + struct.pack("<I", len(jpg)) + jpg)
        if len(jpg) & 1:
            self.f.write(b"\0")                 # chunks are word-aligned
        self.index.append((off, len(jpg)))
        self.max_chunk = max(self.max_chunk, len(jpg))

    def fps(self):
        n = len(self.index)
        if n < 2 or not self.t1 or self.t1 <= self.t0:
            return 25.0
        return (n - 1) / (self.t1 - self.t0)

    def close(self):
        f, n, fps = self.f, len(self.index), self.fps()
        movi_end = f.tell()
        f.write(b"idx1" + struct.pack("<I", 16 * n))
        for off, size in self.index:
            f.write(b"00dc" + struct.pack("<III", 0x10, off, size))
        end = f.tell()
        f.seek(4)
        f.write(struct.pack("<I", end - 8))
        f.seek(self.movi - 4)
        f.write(struct.pack("<I", movi_end - self.movi))
        f.seek(self.avih)
        f.write(struct.pack("<4I", int(1e6 / fps), int(self.max_chunk * fps), 0, 0x10))
        f.write(struct.pack("<I", n))                       # dwTotalFrames
        f.seek(self.avih + 28)
        f.write(struct.pack("<I", self.max_chunk + 8))      # dwSuggestedBufferSize
        f.seek(self.strh + 20)
        f.write(struct.pack("<IIII", 1000, int(round(fps * 1000)), 0, n))  # scale, rate, start, length
        f.write(struct.pack("<I", self.max_chunk + 8))
        f.close()
        return {"file": self.path.name, "frames": n, "fps": round(fps, 2), "bytes": end}


class Recorder:
    def __init__(self, camera, arm, root):
        self.cam, self.arm, self.root = camera, arm, Path(root)
        self.lock = threading.Lock()
        self.active = None
        self.last = None
        self.error = None

    # ------------------------------------------------------------ commands --
    def start(self, label=""):
        with self.lock:
            if self.active:
                raise ValueError("already recording")
            st = self.cam.state()
            if not st["live"]:
                raise ValueError("the camera isn't live, so there is nothing to record")
            label = "".join(c for c in str(label or "") if c.isalnum() or c in "-_")[:40]
            name = time.strftime("rec_%Y%m%d_%H%M%S") + ("_" + label if label else "")
            d = self.root / name
            d.mkdir(parents=True, exist_ok=False)
            csv_file = open(d / "joints.csv", "w", newline="", encoding="utf-8")
            w = csv.writer(csv_file)
            w.writerow(["frame", "t", "t_rel", "part"] + [
                f"{m['name']}.{k}" for m in self._motors() for k in ("pos", "deg", "goal", "load", "torque")])
            self.active = {
                "dir": d, "name": name, "started": time.time(), "csv_file": csv_file, "csv": w,
                "avi": None, "parts": [], "frames": 0, "bytes": 0,
                "camera": {k: st[k] for k in ("url", "sim", "width", "height")},
                "board": dict(self.cam.board or {}),
                "motors_at_start": self._calibration(),
            }
            self.error = None
            return {"recording": str(d)}

    def stop(self):
        with self.lock:
            a, self.active = self.active, None
            if not a:
                return {"recording": None}
            if a["avi"]:
                a["parts"].append(a["avi"].close())
            a["csv_file"].close()
            dur = time.time() - a["started"]
            meta = {
                "started": time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(a["started"])),
                "duration_s": round(dur, 2), "frames": a["frames"],
                "fps": round(a["frames"] / dur, 2) if dur > 0 else 0,
                "video_parts": a["parts"], "camera": a["camera"], "camera_settings": a["board"],
                "joints": {str(m["id"]): m["name"] for m in self._motors()},
                "units": {"pos": "motor steps, 0-4095 (signed if outside)", "goal": "motor steps",
                          "deg": f"(pos - {CENTER}) / {STEPS_PER_DEG:.3f}; real joint angle only for "
                                 "calibrated joints, before any DIR sign from remote.py",
                          "load": "percent of max torque, signed", "torque": "1 = holding"},
                "calibration_at_start": a["motors_at_start"],
                "sync": "row N of joints.csv is video frame N; joint values are the latest "
                        "panel poll (~30 Hz) at the frame's arrival time",
            }
            (a["dir"] / "meta.json").write_text(json.dumps(meta, indent=2))
            self.last = {"dir": str(a["dir"]), "name": a["name"], "frames": a["frames"],
                         "seconds": round(dur, 1), "mb": round(a["bytes"] / 1e6, 1)}
            return {"saved": str(a["dir"]), **self.last}

    # ---------------------------------------------------------- the frames --
    def on_frame(self, jpg, t):
        """Called by the camera for every frame it receives (camera thread)."""
        if not self.active:
            return
        with self.lock:
            a = self.active
            if not a:
                return
            try:
                if a["avi"] is None or a["avi"].size > SPLIT_BYTES:
                    if a["avi"]:
                        a["parts"].append(a["avi"].close())
                    from camera import jpeg_size
                    w, h = jpeg_size(jpg)
                    n = len(a["parts"]) + 1
                    a["avi"] = AviWriter(a["dir"] / ("video.avi" if n == 1 else f"video_{n:03d}.avi"), w, h)
                a["avi"].add(jpg, t)
                row = [a["frames"], f"{t:.4f}", f"{t - a['started']:.4f}", len(a["parts"]) + 1]
                for m in self._motors():
                    pos = m.get("pos")
                    row += [pos, f"{(pos - CENTER) / STEPS_PER_DEG:.2f}" if pos is not None else "",
                            m.get("goal"), m.get("load"), int(bool(m.get("torque")))]
                a["csv"].writerow(row)
                a["frames"] += 1
                a["bytes"] += len(jpg)
            except OSError as e:                # disk full, folder deleted: stop cleanly
                self.error = f"recording stopped: {e}"
                threading.Thread(target=self.stop, daemon=True).start()

    # ------------------------------------------------------------- helpers --
    def _motors(self):
        if self.arm is None:
            return []
        return [self.arm.motors[i] for i in sorted(self.arm.motors)]

    def _calibration(self):
        return {str(m["id"]): {"name": m["name"], "homing_offset": m.get("offset"),
                               "min": m.get("lo"), "max": m.get("hi")} for m in self._motors()}

    def state(self):
        a = self.active
        if not a:
            return {"on": False, "last": self.last, "error": self.error}
        return {"on": True, "name": a["name"], "dir": str(a["dir"]), "frames": a["frames"],
                "seconds": round(time.time() - a["started"], 1), "mb": round(a["bytes"] / 1e6, 1),
                "part": len(a["parts"]) + 1, "last": self.last, "error": self.error}
