# control — the hands (Task 2)

Two halves that speak the JSON-line protocol from
[docs/architecture.md](../docs/architecture.md):

| Folder | Runs on | Purpose |
|---|---|---|
| [`ev3/`](ev3/) | EV3 brick (Python 3.5) | Motors, edge sensor, **edge lock** |
| [`src/roberta_control/`](src/roberta_control/) | Mac | `Robot` protocol, `TcpRobot` client, `FakeRobot` |

The safety rule lives on the EV3 only (`ev3/safety.py`). The Mac side never
decides whether a move is safe; it just reports `CommandRefused("edge")`.
