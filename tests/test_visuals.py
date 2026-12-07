import supervisor_config
import visuals


class FakeSupervisor:
    """Records setLabel() calls instead of drawing"""

    def __init__(self):
        self.labels = {}

    # Webots' name
    def setLabel(self, label_id, text, x, y, size, color, transparency, font):
        self.labels[label_id] = (text, x, y, size, color, transparency, font)


def test_routes_name_the_entrances():
    """Robot 1 drives from A to B and robot 2 from B to A, a robot alone returns to A"""
    assert visuals.routes([1, 2]) == {1: "A->B", 2: "B->A"}
    assert visuals.routes([1]) == {1: "A->A"}
    # robot 2 alone starts and ends at B
    assert visuals.routes([2]) == {2: "B->B"}


def test_label_colour_is_the_trail_colour():
    """A robot line has its trail colour as 0xRRGGBB, other lines the plain text colour"""
    supervisor_config.TRAIL_COLORS[1] = (1.0, 0.5, 0.0)
    try:
        assert visuals.label_color(1) == 0xFF8000
    finally:
        supervisor_config.TRAIL_COLORS[1] = (0.0, 0.3, 1.0)
    assert visuals.label_color(None) == supervisor_config.LABEL_COLOR


def test_trail_colours_never_look_like_a_survivor():
    """No trail colour passes the camera's survivor test (red >= 2 x green and blue)"""
    for red, green, blue in supervisor_config.TRAIL_COLORS.values():
        assert red < 2 * max(green, blue)


def test_draw_overlay_puts_one_line_per_label_on_a_panel():
    """Every line is a label one step below the last, with a panel line behind it, unused slots are empty"""
    s = supervisor_config
    fake = FakeSupervisor()
    visuals.draw_overlay(fake, [("t = 1.0 s", None), ("R1 A->B: done", 1)])
    assert len(fake.labels) == 2 * s.MAX_LINES
    text, x, y, *_ = fake.labels[s.LABEL_ID + 1]
    assert (text, x) == ("R1 A->B: done", s.LABEL_X)
    assert abs(y - (s.LABEL_Y + s.LABEL_LINE_STEP)) < 1e-12
    panel = fake.labels[s.LABEL_ID + s.MAX_LINES + 1][0]
    assert panel == s.PANEL_CHAR * (len("R1 A->B: done") + 1)
    assert fake.labels[s.LABEL_ID + 2][0] == ""
    assert fake.labels[s.LABEL_ID + s.MAX_LINES + 2][0] == ""
