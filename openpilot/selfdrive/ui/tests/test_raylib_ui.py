import time
from types import SimpleNamespace
from unittest.mock import patch

from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.test.helpers import with_processes


class TestRaylibUi(OpenpilotTestCase):
  @with_processes(["ui"])
  def test_raylib_ui(self):
    """Test initialization of the UI widgets is successful."""
    time.sleep(1)

  def test_egpu_temperatures_reset_at_drive_transition(self):
    from openpilot.selfdrive.ui.mici.onroad import egpu_temperature_overlay as overlay_module

    with patch.object(overlay_module, "ui_state") as state, patch.object(overlay_module.gui_app, "font"):
      state.started = True
      state.status = overlay_module.UIStatus.ENGAGED
      state.sm.alive = {"chestnutState": True}
      state.sm.valid = {"chestnutState": True}
      state.sm.updated = {"chestnutState": False}
      state.sm.__getitem__.return_value = SimpleNamespace(tempC=45, memoryTempC=55)
      overlay = overlay_module.EgpuTemperatureOverlay()
      reset_drive = state.add_offroad_transition_callback.call_args.args[0]

      state.received_since_started.return_value = True
      overlay._update_state()
      assert overlay._shown_this_drive
      assert (overlay._core_temp, overlay._vram_temp) == (45.0, 55.0)

      reset_drive()
      state.received_since_started.return_value = False
      overlay._update_state()
      assert not overlay._shown_this_drive
      assert (overlay._core_temp, overlay._vram_temp) == (None, None)
