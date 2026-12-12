import os
import re
import subprocess
import time
from collections import deque
from collections.abc import Callable
from enum import StrEnum


class UpdatePhase(StrEnum):
  CHECK = "check"
  FETCH = "fetch"
  COUNT = "count"
  COMPRESS = "compress"
  RECEIVE = "receive"
  UNPACK = "unpack"
  RESOLVE = "resolve"
  APPLY = "apply"
  EXTRA = "extra"
  FINALIZE = "finalize"


GIT_PHASES = {
  "Counting objects": UpdatePhase.COUNT,
  "Compressing objects": UpdatePhase.COMPRESS,
  "Receiving objects": UpdatePhase.RECEIVE,
  "Unpacking objects": UpdatePhase.UNPACK,
  "Resolving deltas": UpdatePhase.RESOLVE,
}
GIT_PROGRESS = re.compile(r"^(?:remote: )?([^:]+):\s+(\d{1,3})%")


def parse_git_progress(line: str) -> tuple[UpdatePhase, int] | None:
  if match := GIT_PROGRESS.match(line):
    phase = GIT_PHASES.get(match[1])
    percent = int(match[2])
    if phase is not None and 0 <= percent <= 100:
      return phase, percent
  return None


def run_git_fetch(cmd: list[str], cwd: str, publish: Callable[[UpdatePhase, int], None]) -> str:
  # Git emits both CR-terminated progress updates and LF-terminated diagnostics.
  # Keep the error tail without growing the log on every percentage update.
  tail: deque[str] = deque(maxlen=50)
  last: tuple[UpdatePhase, int] | None = None
  next_publish = 0.0
  with subprocess.Popen(cmd, cwd=cwd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                        encoding="utf-8", errors="replace", env={**os.environ, "LC_ALL": "C"}) as proc:
    assert proc.stdout is not None
    try:
      for line in proc.stdout:
        progress = parse_git_progress(line)
        if progress is None:
          tail.append(line)
          continue
        now = time.monotonic()
        if progress != last and (last is None or progress[0] != last[0] or progress[1] == 100 or now >= next_publish):
          publish(*progress)
          last = progress
          next_publish = now + 0.5
    except BaseException:
      proc.terminate()
      raise
    returncode = proc.wait()
  output = "".join(tail)
  if returncode:
    raise subprocess.CalledProcessError(returncode, cmd, output=output)
  return output
