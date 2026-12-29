"""Short, exclusive transactions for desk-demo. Never steal the bus or the lock."""
from contextlib import contextmanager
import fcntl
import time

from lamp_arm import BASE


@contextmanager
def dispatch():
    deadline = time.monotonic() + 1.0
    with (BASE / 'dispatch.lock').open('a') as handle:
        while True:
            try:
                fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
                break
            except BlockingIOError:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise RuntimeError('desk dispatch busy, check --status') from None
                time.sleep(min(.025, remaining))
        yield
