"""
speech package loader.

- On Jetson / Raspberry Pi: load architecture-specific speech.so when present.
- On x86_64 VMs / PCs: load the pure-Python adapter under speech.x86.
"""
from __future__ import annotations


def _load_native():
    # Import extension module named "speech" (speech.so) from this package.
    from . import speech as native  # type: ignore

    # Touch an attribute to ensure the .so actually initialized.
    _ = native.OpenAIAPI
    return native


try:
    speech = _load_native()
    _backend = "native"
except (ImportError, OSError, AttributeError):
    from . import x86 as speech  # noqa: F401

    _backend = "x86"

# Re-export awake helpers at package level (from speech import awake)
from . import awake  # noqa: E402,F401

__all__ = ["speech", "awake", "_backend"]
