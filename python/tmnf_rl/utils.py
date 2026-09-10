"""Small shared helpers: atomic JSON, hashing, timestamps, CPU affinity."""

from __future__ import annotations

import hashlib
import json
import os
import shutil
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any


LIB_SUFFIX = ".dll" if os.name == "nt" else ".so"
EXE_SUFFIX = ".exe" if os.name == "nt" else ""

CPU_AFFINITY = frozenset({*range(0, 14), *range(16, 30)})
RESERVED_CPUS = frozenset(int(x) for x in os.environ.get("TMNF_RESERVED_CPUS", "").split(",") if x.strip())


def default_physics_library(root: str | Path) -> Path:
    """Default CPU physics library under the project root (``.dll`` on
    Windows, ``.so`` elsewhere). Explicit ``library_path`` arguments always
    win; this only fixes the default."""
    return Path(root) / "build" / f"libtmnf_physics{LIB_SUFFIX}"


def default_cuda_library(root: str | Path) -> Path:
    """Default CUDA training library under the project root."""
    return Path(root) / "build" / f"libtmnf_cuda{LIB_SUFFIX}"


def set_cpu_affinity(cpus: set[int] | frozenset[int]) -> None:
    """Pin the process to ``cpus`` where the OS allows it (Linux).

    No-op elsewhere: Windows has no process-wide affinity call in os, and
    the native pool honors TMNF_PIN_CPUS instead (see src/vec_env.c)."""
    if hasattr(os, "sched_setaffinity"):
        os.sched_setaffinity(0, cpus)


def get_cpu_affinity() -> list[int] | None:
    """Sorted allowed CPUs, or None where the OS cannot report it."""
    if hasattr(os, "sched_getaffinity"):
        return sorted(os.sched_getaffinity(0))
    return None


def ensure_windows_dll_path(library: str | Path) -> None:
    """Register DLL search directories before ctypes loads ``library``.

    Since Python 3.8 the Windows loader no longer resolves a DLL's own
    dependencies through PATH the way native processes do; each directory
    must be added explicitly. Registers the library's own directory
    (installed layouts ship the runtime next to it) and, when gcc is on
    PATH (the supported MinGW workflow), the compiler's bin directory,
    which holds libwinpthread/libgcc. No-op off Windows.
    """
    if os.name != "nt" or not hasattr(os, "add_dll_directory"):
        return
    candidates = [str(Path(library).resolve().parent)]
    gcc = shutil.which("gcc")
    if gcc is not None:
        candidates.append(os.path.dirname(os.path.abspath(gcc)))
    for directory in candidates:
        try:
            os.add_dll_directory(directory)
        except (OSError, FileNotFoundError):
            pass


def utc_now_iso() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def parse_iso(text: str) -> datetime:
    """Parse an ISO-8601 timestamp; naive (offset-less) values are an error.

    A naive datetime silently poisons every age computation against UTC now
    (TypeError deep inside the index rebuild), so it is rejected here.
    """
    if not isinstance(text, str):
        raise ValueError(f"timestamp must be a string, got {type(text).__name__}")
    parsed = datetime.fromisoformat(text)
    if parsed.tzinfo is None or parsed.utcoffset() is None:
        raise ValueError(f"timestamp {text!r} has no UTC offset")
    return parsed


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def json_dumps(payload: Any) -> str:
    return json.dumps(payload, indent=2, sort_keys=True, allow_nan=False) + "\n"


def write_json_atomic(path: Path, payload: Any) -> None:
    """Write temp file in the same directory, fsync, then rename over target."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    data = json_dumps(payload).encode("utf-8")
    try:
        with temporary.open("wb") as handle:
            handle.write(data)
            handle.flush()
            os.fsync(handle.fileno())
        _replace_retry(temporary, path)
    except BaseException:
        # A failed write (disk full, quota) must not leave a partial temp file
        # next to the target; the target itself is untouched.
        temporary.unlink(missing_ok=True)
        raise


def _replace_retry(source: Path, target: Path) -> None:
    """Rename with a bounded retry on PermissionError.

    POSIX renames over an open file; Windows refuses while any process
    holds the target open (a concurrent index reader, a virus scanner).
    The heartbeat and spectate readers hold index.json open continuously,
    so without a retry every Windows index rebuild races them. A
    persistently un-replaceable target still raises the last error.
    """
    error: OSError | None = None
    for _ in range(100):
        try:
            source.replace(target)
            return
        except PermissionError as failure:
            error = failure
            time.sleep(0.01)
    assert error is not None
    raise error


def read_json(path: Path) -> Any:
    return json.loads(Path(path).read_text(encoding="utf-8"))


def enforce_cpu_affinity() -> list[int]:
    """Fail if the process may run on the reserved physical cores.

    Where the OS cannot report affinity (Windows), there is nothing to
    enforce: returns [] and records that. The message names taskset
    because that is the only supported way to set the mask on Linux.
    """
    allowed = get_cpu_affinity()
    if allowed is None:
        return []
    if set(allowed) & RESERVED_CPUS:
        raise RuntimeError(
            "process affinity includes reserved CPUs "
            f"{sorted(set(allowed) & RESERVED_CPUS)}; start with "
            "taskset using CPU IDs outside TMNF_RESERVED_CPUS"
        )
    return allowed


def require_single_gpu_env() -> str:
    """``CUDA_VISIBLE_DEVICES`` must name exactly one GPU index.

    The trainer never picks a GPU itself: the operator says which physical
    card a run may use, and the
    card's name goes into provenance, where ``reproduce`` compares it.
    """
    visible = os.environ.get("CUDA_VISIBLE_DEVICES")
    if visible is None or not visible.isdigit():
        raise RuntimeError(
            "set CUDA_VISIBLE_DEVICES to exactly one GPU index before starting "
            f"TMNF training (got {visible!r})"
        )
    return visible


__all__ = [
    "CPU_AFFINITY",
    "EXE_SUFFIX",
    "LIB_SUFFIX",
    "RESERVED_CPUS",
    "default_cuda_library",
    "default_physics_library",
    "enforce_cpu_affinity",
    "ensure_windows_dll_path",
    "get_cpu_affinity",
    "json_dumps",
    "parse_iso",
    "read_json",
    "require_single_gpu_env",
    "set_cpu_affinity",
    "sha256_file",
    "utc_now_iso",
    "write_json_atomic",
]
