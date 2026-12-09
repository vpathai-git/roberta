import asyncio

from roberta_ui import devices, mcp_server


def test_tools_registered():
    names = {t.name for t in asyncio.run(mcp_server.mcp.list_tools())}
    assert names == {"get_image", "drive", "stop", "status"}


def test_get_image_is_png():
    assert mcp_server.get_image().data.startswith(b"\x89PNG")


def test_drive_refused_at_edge():
    devices.robot().edge_detected = True
    assert mcp_server.drive(50, 50) == "refused: edge"
    assert mcp_server.drive(-50, -50) == "ok"
