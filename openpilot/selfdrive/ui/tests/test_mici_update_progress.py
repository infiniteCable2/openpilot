import unittest
from unittest.mock import patch

from openpilot.selfdrive.ui.mici.layouts.settings.update_progress import format_update_progress
from openpilot.system.ui.lib.multilang import TRANSLATIONS_DIR, load_translations, multilang


class TestMiciUpdateProgress(unittest.TestCase):
  def test_english_progress_and_steps(self):
    with patch.object(multilang, "_translations", {}):
      assert format_update_progress("checking...", "check") == "Checking update\nStep 1/5"
      assert format_update_progress("downloading...", "receive:37") == "Downloading Git\n37 % | Step 2/5"
      assert format_update_progress("downloading...", "resolve:68") == "Resolving deltas\n68 % | Step 2/5"
      assert format_update_progress("downloading...", "apply") == "Applying files\nStep 3/5"
      assert format_update_progress("downloading...", "extra") == "Extra data\nStep 4/5"
      assert format_update_progress("finalizing update...", "finalize") == "Finalizing update\nStep 5/5"

  def test_german_progress_uses_mici_translation(self):
    translations, _ = load_translations(TRANSLATIONS_DIR / "app_de.po")
    with patch.object(multilang, "_translations", translations):
      assert format_update_progress("downloading...", "receive:37") == "Git wird geladen\n37 % | Schritt 2/5"
      assert format_update_progress("downloading...", "apply") == "Dateien ablegen\nSchritt 3/5"

  def test_missing_or_stale_progress_preserves_existing_status(self):
    assert format_update_progress("downloading...", "") == "downloading..."
    assert format_update_progress("checking...", "receive:37") == "checking..."
    assert format_update_progress("downloading...", "receive:xyz") == "downloading..."
    assert format_update_progress("idle", "receive:37") == "idle"
