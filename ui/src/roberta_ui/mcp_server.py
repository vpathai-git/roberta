"""MCP server: Claude's remote control. Claude only sees what the Kinect sees."""

from __future__ import annotations

from mcp.server.mcpserver import Image, MCPServer

from roberta_control import CommandRefused
from roberta_ui import devices

mcp = MCPServer("roberta")


@mcp.tool()
def get_image() -> Image:
    """Current colour image of the table, seen from above by the Kinect."""
    return Image(data=devices.camera().get_frame().color_png(), format="png")


@mcp.tool()
def drive(left: int, right: int, ms: int = 500) -> str:
    """Drive the robot. Wheel speeds -100..100 (positive = forward), duration in ms.

    The robot refuses any forward move while it sees the table edge.
    """
    try:
        devices.robot().drive(left, right, ms)
    except CommandRefused as exc:
        return f"refused: {exc}"
    return "ok"


@mcp.tool()
def stop() -> str:
    """Stop all motors."""
    devices.robot().stop()
    return "ok"


@mcp.tool()
def status() -> dict:
    """Robot status, including whether the edge sensor currently sees the edge."""
    return devices.robot().status()


def main() -> None:
    mcp.run()


if __name__ == "__main__":
    main()
