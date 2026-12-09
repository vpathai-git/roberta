# usb-panel — drive the EV3 from a Mac over USB

A small browser control panel for an EV3 brick running the **stock LEGO
firmware**, connected by **USB cable**. No ev3dev, no Bluetooth, no extra
Python packages. It is separate from the `control/` + `ui/` stack and does not
use its protocol.

- [What you need](#what-you-need)
- [Start it](#start-it)
- [First run: check the directions](#first-run-check-the-directions)
- [Driving by hand](#driving-by-hand)
- [Games](#games)
- [Safety behaviour](#safety-behaviour)
- [Wiring it expects](#wiring-it-expects)
- [Troubleshooting](#troubleshooting)
- [Status](#status)
- [Files](#files)

## What you need

| Thing | Notes |
|---|---|
| A Mac | The USB helper uses macOS APIs; it does not run on Windows or Linux. |
| Xcode command line tools | Provides `swiftc`. Install with `xcode-select --install`. |
| Python 3 | Any recent version. Only the standard library is used. |
| EV3 brick, stock firmware | Switched on, connected with the mini-USB cable (the "PC" port on the brick). |

## Start it

```bash
git clone https://github.com/vpathai-git/roberta.git
cd roberta/usb-panel
python3 server.py
```

1. The first run prints `Building USB bridge (first run only)...` and takes a
   few seconds.
2. It then prints `EV3 control panel: http://127.0.0.1:8765`. Open that address
   in a browser.
3. Switch the brick on and plug in the USB cable. The status at the top right
   turns green and says **Connected (USB)** within a second. You can plug and
   unplug the brick while the server runs.
4. Stop the server with `Ctrl+C`. The motors are stopped on exit.

## First run: check the directions

The panel cannot know how the motors are mounted, so check this once. The
settings are remembered in your browser.

1. Lift the robot so the wheels are off the table.
2. Tap **▲**. If the wheels turn backward, tick **Reverse forward/back**.
3. Tap **◀**. If the robot would turn right, tick **Swap left/right**.
4. Tap **Open** on the claw. If it closes, tick **Swap claw open/close**.

The games use the same checkboxes, so do this before playing them.

## Driving by hand

Everything is hold-to-move: the robot moves while the button or key is held
and stops when it is released.

| Action | On screen | Keyboard |
|---|---|---|
| Forward / back | ▲ / ▼ | ↑ / ↓ or W / S |
| Turn left / right (on the spot) | ◀ / ▶ | ← / → or A / D |
| Open / close claw | Open / Close | Q / E |
| Shoot one ball | Shoot | F |
| Beep | Beep | B |
| Success / Fail / Siren / Countdown sounds | Sound buttons | 1 / 2 / 3 / 4 |
| Stop everything | STOP | Space |

- **Speed** sliders set the drive power (default 40%) and claw power
  (default 60%). The claw barely moves below about 50%.
- Turning uses 60% of the drive speed.
- **Sounds:** the games play the Success sound when they finish and the Fail
  sound when they stop with a problem. Edit `SOUNDS` in `server.py` to change
  the melodies.
- **Shooter turn per shot** sets how far the shooter motor spins for one
  shot (default one full turn, 360°). It always fires at full power. If the
  motor spins the wrong way, tick **Reverse shooter**.
- **Sensors** shows live readings: distance in centimetres ("Nothing" when
  nothing is in range), reflected light from both colour sensors and battery
  voltage.

## Games

Each game card shows the steps as it goes and a result line at the end.
**STOP** or **Space** cancels a game at any time. The drive and claw controls
are paused while a game runs.

### Fetch

The robot opens the claw, drives forward until the distance sensor sees an
object, closes the claw, drives back to where it started and lets go.

1. Put an object straight in front of the robot, up to about 50 cm away.
2. Make sure the path and the USB cable are clear.
3. Set **Grab when distance is below**. To find the value, hold the object
   where the claw can grip it, read **Distance** under Sensors, and set the
   slider a little above that number.
4. Press **Start Fetch**.

If no object is seen within 6 seconds the robot stops and says so.

### Stop at the edge

The robot measures how bright the table is, drives slowly forward, and stops
when the reflected light drops to half of that. It then beeps and backs away.

1. Put the robot on the table facing the edge. The colour sensor must point
   down, a few millimetres above the surface, ahead of the front wheels.
2. For the first try, use a strip of dark tape on the table instead of the
   real edge, or keep a hand ready to catch the robot.
3. Press **Start Stop at the edge**.

The game refuses to start if the sensor does not see a surface, and stops
after 8 seconds if no edge appears.

### Basketball

The robot drives to the ball, grabs it, turns around, carries it to a basket
behind its starting point, drops it and backs away.

The claw only grips; it cannot lift. So the ball cannot go over a basket wall:
the basket needs an **open side facing the robot** (lay it on its side, or
remove one wall).

1. Put the ball straight ahead, up to about 50 cm away.
2. Put the basket straight behind the robot, opening towards it.
3. Set **Basket is behind the start by** to the distance from the robot's
   starting position to the basket, in centimetres.
4. Press **Start Basketball**.

Tuning:

- **Half-turn tuning** is how far the wheels rotate (in degrees) to turn the
  robot around. If it turns less than half a circle, raise it; if it turns too
  far, lower it. The default of 390 is a guess for a standard build.
- Distances assume 5.6 cm wheels. For other wheels change `WHEEL_DIAMETER_CM`
  in `server.py`.
- The grab distance is shared with Fetch.

## Safety behaviour

- Motors stop if the page stops sending commands for 0.6 s (tab closed,
  browser crashed).
- Switching to another window or tab stops the motors and cancels a game.
- Games have time limits (6 s for Fetch, 8 s for the edge game).
- The edge check runs on the Mac, one USB round trip per reading. It is
  slower than the on-brick edge lock in `control/ev3/`; keep the speed low
  near real edges.

## Wiring it expects

| Port | Device |
|---|---|
| A | Claw motor (medium) |
| B | Shooter motor (medium) |
| C, D | Left and right drive motors (large) |
| 1 | Ultrasonic sensor (distance in cm) |
| 3 | Colour sensor, pointing down (used by the edge game) |
| 4 | Second colour sensor (shown on the page only) |

For a different build, change `LEFT`, `RIGHT`, `CLAW`, `SHOOTER` and the sensor port
constants at the top of `server.py`.

## Troubleshooting

| Problem | What to do |
|---|---|
| `swiftc: command not found` | Run `xcode-select --install`, then start again. |
| Status stays **Not connected** | Check the brick is on and the cable is in the brick's mini-USB "PC" port. Close the LEGO EV3 software if it is open; only one program can use the brick. |
| `Address already in use` | Another copy of the server is running. Stop it, or change `PORT` in `server.py`. |
| Robot moves the wrong way | Use the three checkboxes under **Speed** (see first run). |
| Claw does not move | Raise the claw speed to 60% or more. Check the cable on port A. |
| Fetch never grabs | Raise the grab distance; check **Distance** changes as the object gets closer. |
| Edge game says the sensor sees no surface | The colour sensor is too high or not pointing down. **Reflected light** should read well above 8% over the table. |
| Arrow keys do nothing | Click once on the page background so the browser window has focus. |

## Status

- Driving, claw, beep and sensor reads were tested on a real brick with single
  commands. The web panel and both games have **not** been run on hardware yet.
- Bluetooth serial from macOS 27.2 to the stock firmware did not work in our
  tests (pairing succeeds, the serial channel is refused), so this is USB only.

## Files

| File | Purpose |
|---|---|
| `server.py` | Local web server, EV3 direct commands, game logic |
| `index.html` | The control page |
| `ev3bridge.swift` | Sends EV3 messages over USB HID; compiled on first run |
