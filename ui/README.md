# ui — two ways in (Task 4)

Both front doors use the same `devices.camera()` / `devices.robot()`, so the
human and Claude play with the same robot and the same rules (Task 5).

| Who | Entry point | Run |
|---|---|---|
| Claude | [`mcp_server.py`](src/roberta_ui/mcp_server.py): tools `get_image`, `drive`, `stop`, `status` | `uv run roberta-mcp` |
| Human | [`web.py`](src/roberta_ui/web.py): `/api/image.png`, `/api/drive`, `/api/stop`, `/api/status` | `uv run roberta-web` |

`ROBERTA_FAKE=1` swaps in `FakeCamera` + `FakeRobot`, so this works without
any hardware. `ROBERTA_EV3_HOST` sets the brick's address.

### Register with Claude Code

```bash
claude mcp add roberta -e ROBERTA_FAKE=1 -- uv run --directory /path/to/roberta roberta-mcp
```

## Open work

- [ ] The actual web page (live image + drive buttons)
- [ ] More MCP tools once camera detection exists (`find_objects`, `robot_pose`, ...)
- [ ] The game (Task 5)
