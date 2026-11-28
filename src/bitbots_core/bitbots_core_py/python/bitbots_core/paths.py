"""Locating packages of the workspace (replacement of ``ament_index_python``)."""

from __future__ import annotations

import functools
import os
from pathlib import Path

# Rust crates, Python packages and packages without code (same as the launcher)
_MARKERS = ("Cargo.toml", "pyproject.toml", "package.toml")
_SKIP = {"target", "build", "install", "log", "node_modules", "__pycache__"}


def workspace_root() -> Path:
    """``BB_WORKSPACE`` or the closest parent of the working directory containing ``pixi.toml``."""
    if "BB_WORKSPACE" in os.environ:
        return Path(os.environ["BB_WORKSPACE"])
    here = Path.cwd().resolve()
    for d in (here, *here.parents):
        if (d / "pixi.toml").exists():
            return d
    # Fall back to the location of this package inside the workspace
    for d in Path(__file__).resolve().parents:
        if (d / "pixi.toml").exists():
            return d
    return here


@functools.cache
def _index() -> dict[str, Path]:
    dirs: list[Path] = []
    stack = [workspace_root() / "src"]
    while stack:
        d = stack.pop()
        try:
            entries = list(d.iterdir())
        except OSError:
            continue
        if any((d / m).exists() for m in _MARKERS):
            dirs.append(d)
        stack += [e for e in entries if e.is_dir() and not e.name.startswith(".") and e.name not in _SKIP]
    # Sorted, so the outermost directory of a name wins (e.g. a repository containing a package of its name)
    index: dict[str, Path] = {}
    for d in sorted(dirs):
        index.setdefault(d.name, d)
    return index


def find_package(name: str) -> Path:
    """Directory of a package of the workspace (raises ``KeyError`` if it does not exist)."""
    try:
        return _index()[name]
    except KeyError:
        raise KeyError(f"Package '{name}' not found in {workspace_root() / 'src'}") from None
