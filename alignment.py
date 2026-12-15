"""Signed rightward corrections for each drive preset, stored locally on the Pi."""
import json
import os
import tempfile
from pathlib import Path


class Alignment:
    def __init__(self, cfg):
        self.levels = list(cfg.RPM_LEVELS)
        self.limit = cfg.TRIM_LIMIT
        self.step = cfg.TRIM_STEP
        self.offsets = [0.0] * len(self.levels)
        self.manual = [False] * len(self.levels)
        self.dirty = False

    def adjust(self, level, amount):
        before = self.offsets[level]
        after = max(-self.limit, min(self.limit, before + amount))
        self.offsets[level] = after
        self.dirty |= before != after
        return after - before

    def press(self, level, action):
        if action in ("left", "right"):
            self.adjust(level, self.step if action == "right" else -self.step)
            self.manual[level] = True
        elif action == "reset":
            self.offsets[level] = 0.0
            self.manual[level] = False
        elif action == "auto":
            self.manual[level] = False
        else:
            raise ValueError(f"Unknown trim action {action!r}")
        self.dirty = True

    def load(self, path):
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except FileNotFoundError:
            return
        if not isinstance(data, dict) or data.get("levels") != self.levels:
            raise ValueError("Preset list changed or invalid alignment file")
        offsets, manual = data.get("offsets"), data.get("manual")
        if not all(isinstance(v, list) and len(v) == len(self.levels) for v in (offsets, manual)):
            raise ValueError("Wrong number of trim values")
        if (any(type(v) not in (int, float) or not -self.limit <= v <= self.limit for v in offsets)
                or any(type(v) is not bool for v in manual)):
            raise ValueError("Invalid trim or mode")
        self.offsets, self.manual = offsets, manual
        self.dirty = False

    def save(self, path):
        """Replace the file atomically, only after both outputs have reached zero."""
        if not self.dirty:
            return
        data = dict(levels=self.levels, offsets=self.offsets, manual=self.manual)
        tmp = tempfile.NamedTemporaryFile(dir=path.parent, prefix=path.name + ".",
                                          mode="w", encoding="utf-8", delete=False)
        name = Path(tmp.name)
        try:
            with tmp:
                json.dump(data, tmp, allow_nan=False)
                tmp.write("\n")
                tmp.flush()
                os.fsync(tmp.fileno())
            os.replace(name, path)
            self.dirty = False
        finally:
            name.unlink(missing_ok=True)
