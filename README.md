# roberta

Workshop robot: **LEGO Mindstorms EV3 · Kinect v2 · Claude**.
A robot that drives across the table, moves things, can be played by a human
and by Claude, and never falls off the table.

## Repo layout

| Folder | Part | Workshop task |
|---|---|---|
| [`camera/`](camera/) | The eyes: Kinect v2 colour + depth on the Mac | Task 3 |
| [`control/`](control/) | The hands: EV3 service with edge lock + Mac client | Task 2 |
| [`ui/`](ui/) | Two ways in: web UI for humans, MCP server for Claude | Task 4 (+ game, Task 5) |
| [`docs/`](docs/architecture.md) | Architecture and the contracts between the parts | — |

Task 1 (building the robot) is hardware; put build notes and photos in
`docs/` if useful.

## Quick start (no hardware needed)

```bash
uv sync
uv run pytest
ROBERTA_FAKE=1 uv run roberta-web     # http://127.0.0.1:8000/docs
ROBERTA_FAKE=1 uv run roberta-mcp     # MCP server on stdio
```

Every part has a fake (`FakeCamera`, `FakeRobot`) behind the same interface as
the real hardware, so all teams can start at the same time.

Licences: permissive only (MIT, BSD, Apache-2.0). No GPL/LGPL/AGPL.
