"""Style sheets of the buttons that move the arm and of the Simulate / Execute mode buttons."""

# Buttons that move the arm: green when the move is only simulated, red when the real arm
# moves (Execute). The same colours as the Simulate / Execute mode buttons (2026-12-10).
MOVE_COLORS = {"simulate": ("#247c42", "#2e9452", "#1c6334"), "execute": ("#b3261e", "#c9372c", "#8c1d17")}


def move_button_style(kind, radius=10, padding="6px 10px"):
    """Style of a button that moves the arm: "simulate" (green) or "execute" (red)."""
    background, hover, pressed = MOVE_COLORS[kind]
    return (f"QPushButton, QToolButton {{ padding: {padding}; border-radius: {radius}px; "
            f"border: 1px solid {pressed}; background: {background}; color: white; }} "
            f"QPushButton:hover, QToolButton:hover {{ background: {hover}; }} "
            f"QPushButton:pressed, QToolButton:pressed {{ background: {pressed}; }} "
            "QPushButton:disabled, QToolButton:disabled { background: #555; border-color: #555; color: #999; }")


def mode_button_style(kind):
    """Simulate (green) / Execute (red) mode button: plain until checked."""
    background = MOVE_COLORS[kind][0]
    return ("QPushButton { padding: 6px 10px; border-radius: 10px; border: 1px solid #777; } "
            f"QPushButton:checked {{ background: {background}; color: white; }} "
            "QPushButton:disabled { color: #888; }")


EXECUTE_STYLE = mode_button_style("execute")
# Execute is on but the robot cannot take commands (or is being switched on).
EXECUTE_WARNING_STYLE = " QPushButton:checked { background: #e0a000; color: black; }"
