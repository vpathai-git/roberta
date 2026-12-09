"""Robot service on the EV3. Listens for JSON-line commands over TCP.

Run on the brick:  python3 service.py [--no-edge-lock]
Protocol: see docs/architecture.md. Python 3.5 compatible.
"""

import json
import socketserver
import sys

from safety import EDGE_LOCK, is_allowed

PORT = 9000


class Hardware(object):
    """Thin wrapper around ev3dev2. TODO (Task 2): pick real ports + sensor."""

    def __init__(self):
        from ev3dev2.motor import OUTPUT_B, OUTPUT_C, MoveTank
        from ev3dev2.sensor.lego import ColorSensor

        self.tank = MoveTank(OUTPUT_B, OUTPUT_C)
        self.edge_sensor = ColorSensor()

    def edge_detected(self):
        # Table surface reflects, the void below does not. Threshold TBD.
        return self.edge_sensor.reflected_light_intensity < 5

    def drive(self, left, right, ms):
        self.tank.on_for_seconds(left, right, ms / 1000.0, block=False)

    def stop(self):
        self.tank.off()


def handle(command, hw, edge_lock):
    cmd = command.get("cmd")
    edge = hw.edge_detected()
    if cmd == "status":
        return {"ok": True, "edge": edge, "edge_lock": edge_lock}
    allowed, reason = is_allowed(command, edge, edge_lock)
    if not allowed:
        hw.stop()
        return {"ok": False, "error": reason}
    if cmd == "drive":
        hw.drive(command["left"], command["right"], command.get("ms", 500))
        return {"ok": True}
    if cmd == "stop":
        hw.stop()
        return {"ok": True}
    return {"ok": False, "error": "unknown command: {}".format(cmd)}


def main():
    edge_lock = EDGE_LOCK and "--no-edge-lock" not in sys.argv
    hw = Hardware()

    class Handler(socketserver.StreamRequestHandler):
        def handle(self):
            for line in self.rfile:
                try:
                    reply = handle(json.loads(line.decode("utf-8")), hw, edge_lock)
                except Exception as exc:  # never crash the service
                    reply = {"ok": False, "error": str(exc)}
                self.wfile.write((json.dumps(reply) + "\n").encode("utf-8"))

    socketserver.TCPServer.allow_reuse_address = True
    server = socketserver.TCPServer(("0.0.0.0", PORT), Handler)
    print("EV3 service on port {} (edge lock {})".format(PORT, "ON" if edge_lock else "OFF"))
    server.serve_forever()


if __name__ == "__main__":
    main()
