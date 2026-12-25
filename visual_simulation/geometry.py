"""Time-dependent obstacle geometry in recorder seconds and ENU metres."""


def boxes_at(boxes, t):
    """Resolve each moving centre from its activation point, without mutating the scene."""
    result = []
    for box in boxes:
        start, end = box.get("active_s", (0, float("inf")))
        if "active_s" in box and not start <= t < end:
            continue
        if velocity := box.get("velocity_m_s"):
            center = [x + v * (t - start) for x, v in zip(box["center"], velocity, strict=True)]
            box = dict(box, center=center)
        result.append(box)
    return result
