"""Cross-platform exclusive file locking.

POSIX uses ``fcntl.flock`` exactly as before. Windows has no ``flock``, so
``msvcrt.locking`` guards byte 0 instead: whichever process holds that byte
owns the lock. The byte itself carries no data; identity lines and payloads
are written past it. Locks are advisory in both backends (a process that
never locks can still write), matching the previous semantics.
"""

from __future__ import annotations

import os
from typing import IO, Any


if os.name == "nt":
    import msvcrt

    # LockFileEx denies reads overlapping the locked range to other
    # handles, so byte 0 is unusable: the holder's identity line lives
    # there and contenders must read it while the holder holds the lock.
    # Lock a byte far beyond any content instead; ranges need not exist.
    _LOCK_OFFSET = 1 << 40

    def _position_lock_region(file: IO[Any]) -> None:
        file.seek(_LOCK_OFFSET)

    def lock_exclusive_nonblocking(file: IO[Any]) -> bool:
        """Take the lock or return False when another process holds it."""
        _position_lock_region(file)
        try:
            msvcrt.locking(file.fileno(), msvcrt.LK_NBLCK, 1)
        except OSError:
            return False
        return True

    def lock_exclusive_blocking(file: IO[Any]) -> None:
        _position_lock_region(file)
        msvcrt.locking(file.fileno(), msvcrt.LK_LOCK, 1)

    def unlock(file: IO[Any]) -> None:
        try:
            _position_lock_region(file)
            msvcrt.locking(file.fileno(), msvcrt.LK_UNLCK, 1)
        except OSError:
            pass

else:
    import fcntl

    def lock_exclusive_nonblocking(file: IO[Any]) -> bool:
        try:
            fcntl.flock(file.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return False
        return True

    def lock_exclusive_blocking(file: IO[Any]) -> None:
        fcntl.flock(file.fileno(), fcntl.LOCK_EX)

    def unlock(file: IO[Any]) -> None:
        fcntl.flock(file.fileno(), fcntl.LOCK_UN)


__all__ = [
    "lock_exclusive_blocking",
    "lock_exclusive_nonblocking",
    "unlock",
]
