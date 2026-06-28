"""Project save/load JSON."""

from __future__ import annotations

import json
from pathlib import Path

from tow_tracker.models.scene import SiteState


def save_project(state: SiteState, path: str | Path) -> None:
    path = Path(path)
    with path.open("w", encoding="utf-8") as f:
        json.dump(state.to_dict(), f, indent=2)


def load_project(path: str | Path) -> SiteState:
    path = Path(path)
    with path.open("r", encoding="utf-8") as f:
        data = json.load(f)
    return SiteState.from_dict(data)
