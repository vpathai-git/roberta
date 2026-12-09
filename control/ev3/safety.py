"""Edge lock: the EV3 has the final say. Pure logic, no hardware imports.

Python 3.5 compatible (ev3dev): no f-strings, no dataclasses, no annotations.
"""

EDGE_LOCK = True  # Task 2 needs one version with and one without


def is_allowed(command, edge_detected, edge_lock=EDGE_LOCK):
    """Return (allowed, reason).

    While the edge sensor sees the edge, any command that turns a wheel
    forward is refused. Pure reversing and stop always work.
    """
    if not edge_lock or not edge_detected:
        return True, None
    if command.get("cmd") != "drive":
        return True, None
    if command.get("left", 0) > 0 or command.get("right", 0) > 0:
        return False, "edge"
    return True, None
