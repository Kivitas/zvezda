"""Recording header: schema hash, git SHA, config hash, seed."""
from __future__ import annotations

import hashlib
import subprocess
from collections.abc import Iterable
from pathlib import Path

_PACKAGE_DIR = Path(__file__).resolve().parents[1]  # core/zvezda
_REPO_ROOT = _PACKAGE_DIR.parents[1]
_SCHEMA_FILES = (_REPO_ROOT / "proto" / "zvezda.proto", _PACKAGE_DIR / "messages.py")


def schema_hash() -> str:
    """SHA-256 (hex) of ``proto/zvezda.proto`` followed by ``messages.py``; "unknown" if missing."""
    digest = hashlib.sha256()
    try:
        for path in _SCHEMA_FILES:
            digest.update(path.read_bytes())
    except OSError:
        return "unknown"
    return digest.hexdigest()


def git_sha() -> str:
    """Commit of the repository holding this package, or "unknown"."""
    try:
        out = subprocess.run(
            ["git", "rev-parse", "HEAD"], cwd=_REPO_ROOT, capture_output=True, text=True, timeout=5,
            check=True,
        )
    except (OSError, subprocess.SubprocessError):
        return "unknown"
    return out.stdout.strip() or "unknown"


def config_hash(paths: Iterable[str | Path]) -> str:
    """SHA-256 (hex) over the names and contents of config files, independent of argument order."""
    digest = hashlib.sha256()
    for path in sorted((Path(p) for p in paths), key=lambda p: (p.name, str(p))):
        content = path.read_bytes()
        digest.update(f"{path.name}\0{len(content)}\0".encode())
        digest.update(content)
    return digest.hexdigest()
