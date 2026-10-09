"""Patch helpers for the release tooling, which is split across ``tools/release/release_*.py``.

Modules bind each other's names by value (``from .release_git import GitRepository``), so a
patch must replace the name in every release module that holds it. These helpers do that and
otherwise mirror ``patch.object(module, name, ...)`` and ``monkeypatch.setattr(module, name, ...)``.
"""

from __future__ import annotations

from collections.abc import Iterator
from contextlib import ExitStack, contextmanager
import importlib
from pathlib import Path
from types import ModuleType
from typing import Any
from unittest import mock

import pytest

_RELEASE_DIR = Path(__file__).parents[2] / "tools" / "release"
_MODULE_NAMES = ("gimbal_release", *sorted(path.stem for path in _RELEASE_DIR.glob("release_*.py")))


def _release_modules() -> list[ModuleType]:
    return [importlib.import_module(f"tools.release.{name}") for name in _MODULE_NAMES]


def _binders(name: str) -> tuple[Any, list[ModuleType]]:
    """Return the object the release tooling defines under ``name`` and every module binding it."""
    holders = [module for module in _release_modules() if name in vars(module)]
    if not holders:
        raise AttributeError(f"no release module defines {name!r}")
    original = vars(holders[0])[name]
    bound = [module for module in holders if vars(module)[name] is original]
    unrelated = [module.__name__ for module in holders if vars(module)[name] is not original]
    if unrelated:
        raise AssertionError(f"{name!r} is bound to different objects in {unrelated}; patch the owning module directly")
    return original, bound


@contextmanager
def patch_release(name: str, new: Any = mock.DEFAULT, **kwargs: Any) -> Iterator[Any]:
    """``patch.object`` for a release name; one replacement is shared by every module that binds it."""
    _, bound = _binders(name)
    replacement = mock.MagicMock(**kwargs) if new is mock.DEFAULT else new
    with ExitStack() as stack:
        for module in bound:
            stack.enter_context(mock.patch.object(module, name, replacement))
        yield replacement


def set_release(monkeypatch: pytest.MonkeyPatch, name: str, value: Any) -> None:
    """``monkeypatch.setattr`` for a release name, applied to every module that binds it."""
    _, bound = _binders(name)
    for module in bound:
        monkeypatch.setattr(module, name, value)
