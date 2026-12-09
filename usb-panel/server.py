#!/usr/bin/env python3
"""Local control panel for a LEGO EV3 robot connected by USB.

Run:  python3 server.py      then open http://127.0.0.1:8765
"""
import atexit
import json
import os
import struct
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
PORT = 8765

# Wiring (EV3 output port bitmasks: A=1, B=2, C=4, D=8)
LEFT, RIGHT, CLAW = 4, 8, 1
# Sensor ports are numbered from 0: port 1 -> 0, port 2 -> 1, port 3 -> 2
IR_PORT, TOUCH_PORT, COLOR_PORT = 0, 1, 2

# Motors stop if the page stops sending commands for this long (seconds).
DEADMAN = 0.6


def build_bridge():
    src = os.path.join(HERE, "ev3bridge.swift")
    exe = os.path.join(HERE, "ev3bridge")
    if not os.path.exists(exe) or os.path.getmtime(exe) < os.path.getmtime(src):
        print("Building USB bridge (first run only)...")
        subprocess.run(["swiftc", "-O", src, "-o", exe], check=True)
    return exe


class Brick:
    def __init__(self, exe):
        self.exe = exe
        self.lock = threading.Lock()
        self.proc = None
        self.counter = 0

    def _ensure(self):
        if self.proc is None or self.proc.poll() is not None:
            self.proc = subprocess.Popen(
                [self.exe], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1
            )

    def send(self, code, globals_size=0):
        """Send bytecodes as a direct command. Returns reply data bytes, or None on failure."""
        with self.lock:
            self._ensure()
            self.counter = (self.counter + 1) & 0xFFFF
            body = struct.pack("<HBH", self.counter, 0x00, globals_size) + bytes(code)
            msg = struct.pack("<H", len(body)) + body
            try:
                self.proc.stdin.write(msg.hex() + "\n")
                self.proc.stdin.flush()
                line = self.proc.stdout.readline().strip()
            except (BrokenPipeError, OSError):
                self.proc = None
                return None
            if not line or line.startswith("ERR"):
                return None
            raw = bytes.fromhex(line)
            if len(raw) < 5 or raw[4] != 0x02:
                return None
            return raw[5:]


def lc(value):
    """Encode a small signed number as an EV3 one-byte constant."""
    return [0x81, int(value) & 0xFF]


def clamp(v, lo=-100, hi=100):
    return max(lo, min(hi, int(v)))


def cmd_power(ports_powers):
    code, mask = [], 0
    for port, power in ports_powers:
        code += [0xA4, 0x00, port] + lc(clamp(power))  # opOutput_Power
        mask |= port
    return code + [0xA6, 0x00, mask]  # opOutput_Start


def cmd_stop(mask, brake=True):
    return [0xA3, 0x00, mask, 1 if brake else 0]  # opOutput_Stop


class Cancelled(Exception):
    pass


class GameError(Exception):
    pass


GAMES = {
    "fetch": ["Open the claw", "Drive to the object", "Grab it", "Bring it back", "Let go"],
    "edge": ["Check the surface", "Drive forward", "Stop at the edge", "Back away"],
}
GAME_DRIVE_POWER = {"fetch": 30, "edge": 25}
FETCH_MAX_SECONDS = 6
EDGE_MAX_SECONDS = 8


class Robot:
    def __init__(self, brick):
        self.brick = brick
        self.moving = 0  # bitmask of ports currently driven
        self.last_cmd = 0.0
        self.cancel = False
        self.game = {"name": None, "running": False, "step": 0, "steps": [], "message": "", "ok": None}
        self.game_lock = threading.Lock()
        threading.Thread(target=self._watchdog, daemon=True).start()

    # ---- manual control ----
    def drive(self, left, right):
        if self.game["running"]:
            return False
        if left == 0 and right == 0:
            return self.stop(LEFT | RIGHT)
        ok = self.brick.send(cmd_power([(LEFT, left), (RIGHT, right)])) is not None
        self.moving |= LEFT | RIGHT
        self.last_cmd = time.time()
        return ok

    def claw(self, power):
        if self.game["running"]:
            return False
        if power == 0:
            return self.stop(CLAW)
        ok = self.brick.send(cmd_power([(CLAW, power)])) is not None
        self.moving |= CLAW
        self.last_cmd = time.time()
        return ok

    def stop(self, mask=LEFT | RIGHT | CLAW):
        if self.game["running"]:
            return True  # the game owns the motors; only a full stop cancels it
        ok = self.brick.send(cmd_stop(mask)) is not None
        self.moving &= ~mask
        return ok

    def stop_all(self):
        """STOP button: cancels a running game and stops every motor."""
        self.cancel = True
        ok = self.brick.send(cmd_stop(LEFT | RIGHT | CLAW)) is not None
        self.moving = 0
        return ok

    # ---- games ----
    def start_game(self, name, opts):
        if name not in GAMES:
            return False
        with self.game_lock:
            if self.game["running"]:
                return False
            self.cancel = False
            self.game = {"name": name, "running": True, "step": 0, "steps": GAMES[name],
                         "message": "Starting...", "ok": None}
        threading.Thread(target=self._run_game, args=(name, opts), daemon=True).start()
        return True

    def _run_game(self, name, opts):
        try:
            message = self._game_fetch(opts) if name == "fetch" else self._game_edge(opts)
            ok = True
        except Cancelled:
            message, ok = "Stopped by you.", False
        except GameError as e:
            message, ok = str(e), False
        except Exception as e:  # never leave motors running on a bug
            message, ok = f"Unexpected error: {e}", False
        self.brick.send(cmd_stop(LEFT | RIGHT | CLAW))
        self.moving = 0
        self.game.update(running=False, message=message, ok=ok)

    def _step(self, index, message):
        self._check()
        self.game.update(step=index, message=message)

    def _check(self):
        if self.cancel:
            raise Cancelled()

    def _do(self, code, globals_size=0):
        self._check()
        data = self.brick.send(code, globals_size)
        if data is None:
            raise GameError("Lost the connection to the robot. Check the USB cable.")
        return data

    def _wait(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            self._check()
            time.sleep(0.02)

    def _sensors(self):
        s = self.status()
        if not s.get("connected"):
            raise GameError("Lost the connection to the robot. Check the USB cable.")
        return s

    def _light(self):
        data = self._do([0x99, 0x1D, 0x00, COLOR_PORT, 0x00, 0x00, 0x01, 0x60], 4)
        v = struct.unpack("<f", data[:4])[0]
        return None if v != v else v

    def _wheel_count(self):
        data = self._do([0xB3, 0x00, 2, 0x60], 4)  # opOutput_Get_Count, port C
        return struct.unpack("<i", data[:4])[0]

    def _move_claw(self, power, seconds=1.0):
        self._do(cmd_power([(CLAW, power)]))
        self._wait(seconds)
        self._do(cmd_stop(CLAW))

    def _game_fetch(self, opts):
        fwd = -1 if opts.get("flipDrive") else 1
        open_dir = -1 if opts.get("flipClaw") else 1
        claw_power = clamp(opts.get("clawPower", 60), 30, 100)
        grab_at = clamp(opts.get("grab", 12), 1, 60)
        power = GAME_DRIVE_POWER["fetch"] * fwd

        self._step(0, "Opening the claw.")
        self._move_claw(claw_power * open_dir)

        self._step(1, "Driving forward, looking for an object.")
        first = self._sensors()["distance"]
        if first is None:
            raise GameError("The distance sensor on port 1 is not answering.")
        start_count = self._wheel_count()
        self._do(cmd_power([(LEFT, power), (RIGHT, power)]))
        t0 = time.time()
        while True:
            d = self._sensors()["distance"]
            if d is not None and d <= grab_at:
                break
            if time.time() - t0 > FETCH_MAX_SECONDS:
                self._do(cmd_stop(LEFT | RIGHT))
                raise GameError(
                    f"No object found within {FETCH_MAX_SECONDS} seconds, so I stopped. "
                    "Put the object straight ahead and closer, or raise the grab distance.")
        self._do(cmd_stop(LEFT | RIGHT))
        forward_time = time.time() - t0
        travelled = self._wheel_count() - start_count

        self._step(2, "Object reached. Closing the claw.")
        self._move_claw(-claw_power * open_dir)

        self._step(3, "Driving back to the start.")
        if abs(travelled) > 10:
            sign = 1 if travelled > 0 else -1
            self._do(cmd_power([(LEFT, -power), (RIGHT, -power)]))
            t1 = time.time()
            while (self._wheel_count() - start_count) * sign > 10:
                if time.time() - t1 > forward_time * 1.5 + 1:
                    break
            self._do(cmd_stop(LEFT | RIGHT))

        self._step(4, "Letting go.")
        self._move_claw(claw_power * open_dir)
        self.beep()
        return "Done. The object is back at the start."

    def _game_edge(self, opts):
        fwd = -1 if opts.get("flipDrive") else 1
        power = GAME_DRIVE_POWER["edge"] * fwd

        self._step(0, "Measuring how bright the surface is.")
        samples = []
        for _ in range(5):
            v = self._light()
            if v is not None:
                samples.append(v)
            self._wait(0.05)
        if not samples:
            raise GameError("The colour sensor on port 3 is not answering.")
        surface = sum(samples) / len(samples)
        if surface < 8:
            raise GameError(
                f"The colour sensor does not see a surface (it reads {surface:.0f}%). "
                "It must point down, a few millimetres above the table.")
        limit = surface * 0.5

        self._step(1, f"Driving forward. Surface reads {surface:.0f}%; I stop below {limit:.0f}%.")
        self._do(cmd_power([(LEFT, power), (RIGHT, power)]))
        t0 = time.time()
        seen = None
        while time.time() - t0 < EDGE_MAX_SECONDS:
            v = self._light()
            if v is not None and v < limit:
                seen = v
                break
        self._do(cmd_stop(LEFT | RIGHT))
        if seen is None:
            return f"No edge found in {EDGE_MAX_SECONDS} seconds, so I stopped."

        self._step(2, "Edge found. Stopped.")
        self.beep()
        self._wait(0.3)

        self._step(3, "Backing away from the edge.")
        self._do(cmd_power([(LEFT, -power), (RIGHT, -power)]))
        self._wait(0.6)
        self._do(cmd_stop(LEFT | RIGHT))
        return f"Edge found: light fell from {surface:.0f}% to {seen:.0f}%. Stopped and backed away."

    def beep(self):
        # opSound TONE: volume 50, 1000 Hz, 300 ms
        return self.brick.send([0x94, 0x01] + lc(50) + [0x82, 0xE8, 0x03, 0x82, 0x2C, 0x01]) is not None

    def status(self):
        code = []
        for i, port in enumerate((IR_PORT, TOUCH_PORT, COLOR_PORT)):
            # opInput_Device READY_SI: keep current type, mode 0, one value
            code += [0x99, 0x1D, 0x00, port, 0x00, 0x00, 0x01, 0x60 + 4 * i]
        code += [0x81, 0x01, 0x6C]  # opUI_Read GET_VBATT
        data = self.brick.send(code, globals_size=16)
        if data is None or len(data) < 16:
            return {"connected": False}
        ir, touch, color, volts = struct.unpack("<4f", data[:16])

        def clean(x):
            return None if x != x else round(x, 1)  # NaN -> None

        return {
            "connected": True,
            "distance": clean(ir),
            "touch": bool(touch) if touch == touch else None,
            "light": clean(color),
            "battery": clean(volts),
        }

    def _watchdog(self):
        while True:
            time.sleep(0.1)
            if self.moving and not self.game["running"] and time.time() - self.last_cmd > DEADMAN:
                self.stop()


class Handler(BaseHTTPRequestHandler):
    robot = None

    def log_message(self, *args):
        pass

    def _json(self, obj, code=200):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            with open(os.path.join(HERE, "index.html"), "rb") as f:
                body = f.read()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/api/status":
            s = self.robot.status()
            s["game"] = dict(self.robot.game)
            self._json(s)
        else:
            self._json({"error": "not found"}, 404)

    def do_POST(self):
        n = int(self.headers.get("Content-Length") or 0)
        try:
            data = json.loads(self.rfile.read(n) or b"{}")
        except ValueError:
            return self._json({"error": "bad json"}, 400)
        r = self.robot
        if self.path == "/api/drive":
            ok = r.drive(clamp(data.get("left", 0)), clamp(data.get("right", 0)))
        elif self.path == "/api/claw":
            ok = r.claw(clamp(data.get("power", 0)))
        elif self.path == "/api/stop":
            ok = r.stop_all()
        elif self.path == "/api/game":
            ok = r.start_game(data.get("name"), data)
        elif self.path == "/api/beep":
            ok = r.beep()
        else:
            return self._json({"error": "not found"}, 404)
        self._json({"ok": ok})


def main():
    robot = Robot(Brick(build_bridge()))
    Handler.robot = robot
    atexit.register(robot.stop_all)
    server = ThreadingHTTPServer(("127.0.0.1", PORT), Handler)
    print(f"EV3 control panel: http://127.0.0.1:{PORT}   (Ctrl+C to quit)")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print()
        sys.exit(0)


if __name__ == "__main__":
    main()
