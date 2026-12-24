"""Measure aggregate resident memory samples and enforce process-tree limits."""
import subprocess
import time
from contextlib import suppress


def execute(cmd, root, stream, env, timeout, memory_mb=None):
    import psutil
    start = time.monotonic()
    peak = 0
    reason = None
    with subprocess.Popen(cmd, cwd=root, stdout=stream, stderr=subprocess.STDOUT, env=env) as proc:
        while proc.poll() is None:
            children = []
            with suppress(psutil.NoSuchProcess):
                parent = psutil.Process(proc.pid)
                children = parent.children(recursive=True)
                rss = 0
                for child in [parent, *children]:
                    with suppress(psutil.NoSuchProcess):
                        rss += child.memory_info().rss
                peak = max(peak, rss)
            if time.monotonic() - start >= timeout:
                reason = "wall time"
            elif memory_mb and peak > memory_mb * 2**20:
                reason = "memory"
            if reason:
                for child in reversed(children):
                    with suppress(psutil.NoSuchProcess):
                        child.kill()
                proc.kill()
                proc.wait()
                break
            time.sleep(0.05)
    return dict(runtime_seconds=time.monotonic()-start, peak_memory_mb=peak / 2**20 or None,
                returncode=proc.returncode, limit=reason)
