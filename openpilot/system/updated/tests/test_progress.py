import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

from openpilot.system.updated.progress import UpdatePhase, parse_git_progress, run_git_fetch


class TestUpdaterProgress(unittest.TestCase):
  def test_git_progress_phases(self):
    examples = {
      "remote: Counting objects:  12% (3/25)": (UpdatePhase.COUNT, 12),
      "remote: Compressing objects: 100% (12/12), done.": (UpdatePhase.COMPRESS, 100),
      "Receiving objects:  37% (37/100)": (UpdatePhase.RECEIVE, 37),
      "Unpacking objects:  90% (9/10)": (UpdatePhase.UNPACK, 90),
      "Resolving deltas:  68% (17/25)": (UpdatePhase.RESOLVE, 68),
      "Receiving objects: 150%": None,
      "remote: error: Receiving objects: 37%": None,
      "remote: Enumerating objects: 25, done.": None,
    }
    for line, expected in examples.items():
      with self.subTest(line=line):
        assert parse_git_progress(line) == expected

  def test_subprocess_reads_cr_progress_and_keeps_diagnostics(self):
    updates = "\r".join(["Receiving objects: 37%", "Receiving objects: 38%", "Receiving objects: 100%", "Resolving deltas: 68%", ""])
    script = f"import sys; sys.stderr.write({updates!r}); print('fetch summary')"
    progress = []
    with tempfile.TemporaryDirectory() as work, patch("openpilot.system.updated.progress.time.monotonic", return_value=0.0):
      output = run_git_fetch([sys.executable, "-c", script], work, lambda phase, percent: progress.append((phase, percent)))
    assert progress == [(UpdatePhase.RECEIVE, 37), (UpdatePhase.RECEIVE, 100), (UpdatePhase.RESOLVE, 68)]
    assert output == "fetch summary\n"

  def test_fetch_failure_keeps_exit_code_and_diagnostics(self):
    script = "import sys; sys.stderr.write('fatal: network error\\n'); sys.exit(12)"
    with tempfile.TemporaryDirectory() as work, self.assertRaises(subprocess.CalledProcessError) as error:
      run_git_fetch([sys.executable, "-c", script], work, lambda _phase, _percent: None)
    assert error.exception.returncode == 12
    assert error.exception.output == "fatal: network error\n"
