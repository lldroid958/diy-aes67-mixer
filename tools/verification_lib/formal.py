"""Interpret SBY machine status conservatively."""


def status(folder, code):
    path = folder / "status"
    words = path.read_text().split() if path.is_file() else []
    if not words or words[0] not in {"PASS", "FAIL", "UNKNOWN", "TIMEOUT", "ERROR"}:
        return "ERROR"
    if words[0] == "PASS" and code:
        return "ERROR"
    return words[0]
