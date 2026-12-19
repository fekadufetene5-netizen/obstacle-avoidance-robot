"""Input validation helpers.

The GUI reads text from Entry widgets. Text can be empty, non-numeric or out
of range, so every value goes through one of these functions before use. They
raise ``ValueError`` with a short, user-friendly message that the GUI shows
in its status bar.
"""


def parse_int(text, name, low, high):
    """Convert ``text`` to an int in [low, high] or raise ``ValueError``."""
    cleaned = str(text).strip()
    if cleaned == "":
        raise ValueError(f"{name} must not be empty.")
    try:
        value = int(cleaned)
    except ValueError:
        raise ValueError(f"{name} must be a whole number (got '{cleaned}').") from None
    if value < low or value > high:
        raise ValueError(f"{name} must be between {low} and {high}.")
    return value


def parse_optional_int(text, name):
    """Like ``parse_int`` but an empty string returns ``None`` (no limit)."""
    cleaned = str(text).strip()
    if cleaned == "":
        return None
    try:
        return int(cleaned)
    except ValueError:
        raise ValueError(f"{name} must be a whole number (got '{cleaned}').") from None


def parse_float(text, name, low, high):
    """Convert ``text`` to a float in [low, high] or raise ``ValueError``."""
    cleaned = str(text).strip()
    if cleaned == "":
        raise ValueError(f"{name} must not be empty.")
    try:
        value = float(cleaned)
    except ValueError:
        raise ValueError(f"{name} must be a number (got '{cleaned}').") from None
    if value != value or value in (float("inf"), float("-inf")):
        raise ValueError(f"{name} must be a finite number.")
    if value < low or value > high:
        raise ValueError(f"{name} must be between {low} and {high}.")
    return value
