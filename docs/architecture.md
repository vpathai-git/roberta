# Architecture

```
 Kinect v2 ──USB 3──►  Mac                                   ◄── Claude (MCP)
 (camera/)             ├─ camera/   Frame(color, depth)      ◄── Human  (web)
                       ├─ ui/       mcp_server.py, web.py
                       └─ control/  TcpRobot ──Bluetooth──►  EV3 (control/ev3/)
                                                             └─ edge lock
```

Claude only sees what the Kinect sees. The EV3 always has the final say.

## Contracts between the parts

Teams work in parallel against these interfaces; the fakes implement them.

| Contract | Defined in | Fake |
|---|---|---|
| `Camera.get_frame() -> Frame` | `camera/src/roberta_camera/frame.py` | `FakeCamera` |
| `Robot.drive / stop / status` | `control/src/roberta_control/client.py` | `FakeRobot` |
| Mac ⇄ EV3 wire protocol | below | — |

## Mac ⇄ EV3 protocol

TCP port 9000 (over Bluetooth PAN), one JSON object per line, UTF-8.

| Request | Reply |
|---|---|
| `{"cmd": "drive", "left": -100..100, "right": -100..100, "ms": 500}` | `{"ok": true}` or `{"ok": false, "error": "edge"}` |
| `{"cmd": "stop"}` | `{"ok": true}` |
| `{"cmd": "status"}` | `{"ok": true, "edge": bool, "edge_lock": bool}` |

**Edge rule** (`control/ev3/safety.py`): while the edge sensor sees the edge,
every `drive` with a wheel speed > 0 is refused and the motors stop.
Pure reverse and `stop` always work. `--no-edge-lock` disables it for the
"before" demo of the finale.
