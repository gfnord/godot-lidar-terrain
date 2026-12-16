"""Shared pieces: the expected-failure exception and logging (to stderr, so stdout stays for results)."""

from __future__ import annotations

import sys


class PipelineError(Exception):
    """Expected failure: printed as a one-line message, exit code 1."""


def log(msg: str) -> None:
    print(msg, file=sys.stderr, flush=True)
