"""The area bundle's format (docs/bundle-format.md): meta.json's `format` number and reading it back."""

from __future__ import annotations

import json
from pathlib import Path

from .common import PipelineError

BUNDLE_FORMAT = 1


def read_meta(bundle: Path) -> dict:
    """meta.json of the bundle in `bundle`; PipelineError when it is missing or of another format."""
    path = bundle / "meta.json"
    if not path.is_file():
        raise PipelineError(f"{path} not found: not an area bundle (run `lidar-terrain build` first)")
    meta = json.loads(path.read_text())
    if meta.get("format") != BUNDLE_FORMAT:
        raise PipelineError(f"{path}: bundle format {meta.get('format')}, expected {BUNDLE_FORMAT} (run `lidar-terrain build` again)")
    return meta
