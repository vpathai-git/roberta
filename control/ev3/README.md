# ev3 — service on the brick

Runs **on the EV3** (ev3dev, Python 3.5, 64 MB RAM). Not part of the Mac
Python workspace: keep it dependency-free apart from `python-ev3dev2` (MIT,
preinstalled on ev3dev) and Python 3.5 compatible.

```bash
scp safety.py service.py robot@ev3dev.local:~/
ssh robot@ev3dev.local python3 service.py              # with edge lock
ssh robot@ev3dev.local python3 service.py --no-edge-lock
```

## Open work

- [ ] Real motor ports and edge-sensor threshold in `Hardware`
- [ ] Watchdog thread: stop a forward move the moment the edge appears
      (today the check only happens when a command arrives)
- [ ] Bluetooth PAN setup so the Mac reaches the brick by IP
