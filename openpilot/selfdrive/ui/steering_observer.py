"""Passive observer settings and trip review for both display sizes."""
import time

import raylib_nb as rl

from openpilot.selfdrive.locationd.steering_observer_store import CACHE, ENABLE, FREEZE, HUD, STATUS, decode, number, read_reports, reset, status_params
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

BG = rl.Color(12, 19, 25, 255)
CARD = rl.Color(32, 45, 54, 255)
DIM = rl.Color(165, 185, 197, 255)
MINT = rl.Color(99, 222, 189, 255)
BLUE = rl.Color(128, 188, 255, 255)
AMBER = rl.Color(255, 187, 108, 255)


def open_observer():
  if ui_state.is_offroad():
    gui_app.push_widget(SteeringObserverPage())


def text(label, box, size, color=rl.WHITE, bold=False, align="center"):
  font = gui_app.font(FontWeight.SEMI_BOLD if bold else FontWeight.MEDIUM)
  bounds = measure_text_cached(font, label, size)
  if bounds.x > box.width - 4:
    size *= (box.width - 4) / max(bounds.x, 1)
    bounds = measure_text_cached(font, label, size)
  x = box.x if align == "left" else box.x + (box.width - bounds.x) / 2
  rl.draw_text_ex(font, label, rl.Vector2(x, box.y + (box.height - bounds.y) / 2), size, 0, color)


class SteeringObserverStatus(Widget):
  """Optional read-only HUD indicator. Do not retain a stale heartbeat."""
  def __init__(self):
    super().__init__()
    self.next_poll = 0.
    self.live = None
    self.status = None
    self.set_enabled(False)

  def _render(self, rect):
    if not ui_state.started or ui_state.has_alert:
      return
    now = time.monotonic()
    if now >= self.next_poll:
      self.next_poll = now + 1.
      self.status = None
      if ui_state.params.get_bool(HUD) and ui_state.params.get_bool(ENABLE):
        try:
          if self.live is None:
            self.live = status_params()
          self.status = decode(self.live.get(STATUS))
        except (OSError, RuntimeError):
          self.live = None
          return
    if not isinstance(self.status, list) or len(self.status) != 4:
      return
    stamp, count, changed, frozen = self.status
    if not number(stamp) or not 0 <= now - stamp < 3 or type(count) is not int:
      return
    if gui_app.big_ui():
      if rect.width < 1150:
        return
      box = rl.Rectangle(rect.x + 340, rect.y + 58, 300, 58)
      scale = 2.2
    else:
      if rect.width < 410 or rect.height < 230:
        return
      # Keep the optional graph, eGPU temperature panel and torque arc clear.
      below = ui_state.ic_show_egpu_temperatures and ui_state.chestnut_present
      scale = .8 if below else 1.
      y = rect.y + rect.height * .68 + (37 if below else -63)
      box = rl.Rectangle(rect.x + rect.width - 221, y, 144, 15 if below else 23)
    rl.draw_rectangle_rounded(box, .48, 8, rl.Color(10, 23, 31, 175))
    label = tr("Frozen") if frozen else tr("Learning") if changed else tr("Waiting")
    text(f"OBS  {label}  {count}", box, 13 * scale, BLUE if frozen else MINT if changed else DIM)


def comparison_row(report, phase, metric):
  if metric == 3:
    row = report["comparison"]["groups"].get(phase, {})
    models = ("zero", "reference", "dynamic", "v3")
    return [str(int(row.get("predictions", 0)))] + [f"{row[k]:.4f}" if k in row else "—" for k in (m + "_abs_error" for m in models)]
  group = "maneuvers" if metric == 2 else "from_center" if phase == "from_center" else "phases"
  count = "paired" if metric == 1 else "predictions"
  prefix = "paired_" if metric == 1 else ""
  rows = [p for k, p in report.get(group, {}).items() if p.get(count, 0) > 0 and
          (group == "from_center" or f"/{phase}/" in k)]
  n = sum(p[count] for p in rows)
  result = [str(int(n))]
  for model in ("zero", "model", "static", "dynamic"):
    key = f"{prefix}{model}_abs_error"
    if n and all(key in p for p in rows):
      result.append(f"{sum(p[key] * p[count] for p in rows) / n:.4f}")
    else:
      result.append("—")
  return result


class SteeringObserverPage(Widget):
  """A 536 by 240 logical canvas scaled to the current screen."""
  def __init__(self):
    super().__init__()
    self.page = self.trip = self.metric = 0
    self.speed = 2
    self.confirm = False
    self.params = ui_state.params
    self.actions = {}
    self.pressed = None
    self.refresh()

  @property
  def covers_screen(self):
    return True

  def refresh(self):
    self.flags = {key: self.params.get_bool(key) for key in (ENABLE, FREEZE, HUD)}
    self.reports = read_reports(self.params)
    self.tables = {}
    self.params_with_cache = bool(self.params.get(CACHE))
    self.trip = min(self.trip, max(0, len(self.reports) - 1))

  def box(self, x, y, w, h):
    return rl.Rectangle(self.rect.x + x * self.sx, self.rect.y + y * self.sy, w * self.sx, h * self.sy)

  def label(self, value, x, y, w, h, size=14, color=rl.WHITE, bold=False, align="center"):
    text(value, self.box(x, y, w, h), size * self.scale, color, bold, align)

  def button(self, key, label, x, y, w, h, selected=False, tint=MINT):
    box = self.box(x, y, w, h)
    self.actions[key] = box
    rl.draw_rectangle_rounded(box, .38, 10, tint if selected else CARD)
    self.label(label, x + 5, y, w - 10, h, 16, BG if selected else rl.WHITE, selected)

  def hit(self, pos):
    return next((k for k, b in self.actions.items() if b.x <= pos.x < b.x + b.width and b.y <= pos.y < b.y + b.height), None)

  def _handle_mouse_press(self, pos):
    self.pressed = self.hit(pos)

  def _handle_mouse_release(self, pos):
    key, self.pressed = self.pressed, None
    if key is not None and key == self.hit(pos) and ui_state.is_offroad():
      self.activate(key)

  def activate(self, key):
    if not ui_state.is_offroad():
      return
    if self.confirm:
      if key == "erase":
        reset(self.params)
        self.refresh()
        self.page = self.trip = 0
      self.confirm = False
    elif key == "back":
      gui_app.pop_widget()
    elif key == "reset":
      self.confirm = True
    elif key == "trip":
      self.trip = (self.trip + 1) % len(self.reports)
      self.metric = 0
    elif key == "metric":
      self.metric = (self.metric + 1) % (4 if self.reports[self.trip].get("evaluation_version") == 3 else 3)
    elif key in self.flags:
      self.params.put_bool(key, not self.flags[key], block=True)
      self.refresh()
    elif key.startswith("page"):
      self.page = int(key[-1])
    elif key.startswith("speed"):
      self.speed = int(key[-1])

  def _render(self, rect):
    if not ui_state.is_offroad():
      if gui_app.get_active_widget() is self:
        gui_app.pop_widget()
      return
    self.sx, self.sy = rect.width / 536, rect.height / 240
    self.scale = min(self.sx, self.sy)
    self.actions.clear()
    rl.draw_rectangle_rec(rect, BG)
    if self.confirm:
      self.label(tr("Reset Steering Observer?"), 10, 24, 516, 36, 24, AMBER, True)
      self.label(tr("Deletes the learned data and all observer reports."), 10, 72, 516, 28, 17)
      self.label(tr("CurvatureD stays unchanged."), 10, 103, 516, 27, 16, DIM)
      self.button("cancel", tr("Cancel"), 12, 160, 250, 58)
      self.button("erase", tr("Delete observer data"), 274, 160, 250, 58, True, AMBER)
      return
    self.button("back", tr("Back"), 8, 5, 76, 36)
    title = "Steering Observer · MAE (m/s²)" if self.page == 2 and self.reports else "Steering Observer"
    self.label(title, 94, 4, 268, 38, 21, rl.WHITE, True, "left")
    report = self.reports[self.trip] if self.reports else None
    if report:
      self.button("trip", tr("Trip") + f"  {self.trip+1}/{len(self.reports)}  >", 373, 5, 155, 36)
    else:
      self.label(tr("No trips yet"), 368, 5, 160, 36, color=DIM)
    if self.page == 0:
      self.settings(report)
    elif report is None:
      self.label(tr("No report yet"), 14, 78, 508, 34, 20, MINT, True)
      self.label(tr("Enable the observer before the next drive."), 14, 114, 508, 32, 16, DIM)
    elif self.page == 1:
      self.curves(report)
    elif self.page == 2:
      self.dynamics(report)
    else:
      self.quality(report)
    for i, name in enumerate((tr("Settings"), tr("Curves"), tr("Dynamics"), tr("Quality"))):
      self.button("page" + str(i), name, 8 + 131*i, 194, 127, 40, self.page == i)

  def settings(self, report):
    for i, (key, name) in enumerate(((ENABLE, tr("Observer")), (FREEZE, tr("Freeze learning")), (HUD, tr("Live status")))):
      flag = self.flags[key]
      self.button(key, name + "   " + (tr("ON") if flag else tr("OFF")), 8 + (i % 2)*263, 49 + (i//2)*47, 257, 42, flag, BLUE if i == 1 else MINT)
    self.button("reset", tr("Reset data"), 271, 96, 257, 42)
    if self.flags[FREEZE] and not self.params_with_cache:
      message = tr("No learned data yet. Turn off freeze to start learning.")
    elif self.flags[FREEZE]:
      message = tr("Frozen mode scores predictions without updating the learner.")
    else:
      message = tr("Observation only. Steering and CurvatureD stay unchanged.")
    self.label(message, 8, 141, 520, 22, color=DIM)
    if report:
      stamp = report.get("started")
      date = time.strftime("%d.%m. %H:%M", time.gmtime(stamp)) + " UTC" if number(stamp) and 0 < stamp < 4e9 else "—"
      mode = tr("Frozen") if report.get("frozen") else tr("Learning mode")
      self.label(tr("Report") + f"  {date}  /  {mode}  /  {int(report['accepted'])} " + tr("samples"), 8, 165, 520, 23, 15, MINT)
    else:
      self.label(tr("Settings apply on the next drive."), 8, 165, 520, 23, 15, MINT)

  def curves(self, report):
    for i in range(7):
      self.button("speed"+str(i), str((i+1)*20), 8+65*i, 47, 61, 34, self.speed == i)
    self.label("km/h", 464, 47, 64, 34, color=DIM)
    cells = [row[self.speed] for row in report["cells"]]
    values = [c[k] for c in cells for k in ("local", "pooled") if c[k] is not None]
    if not values:
      self.label(tr("No steady maneuvers yet"), 8, 100, 520, 46, 18, DIM)
      return
    limit = max(.1, *map(abs, values))
    for y, value in ((93, limit), (123, 0), (153, -limit)):
      self.label(f"{value:.0%}", 5, y-10, 51, 20, 12, DIM)
      rl.draw_line_ex(self.point(57, y), self.point(518, y), self.scale, CARD)
    for key, color in (("pooled", BLUE), ("local", MINT)):
      last = None
      for i, cell in enumerate(cells):
        v = cell[key]
        if v is None:
          last = None
          continue
        p = self.point(62 + i*41, 123 - 30*v/limit)
        if last is not None:
          rl.draw_line_ex(last, p, 2*self.scale, color)
        rl.draw_circle_v(p, (3.4 if key == "local" else 2.) * self.scale, color)
        last = p
    self.label(tr("Local error"), 6, 164, 120, 23, 13, MINT)
    self.label(tr("All speeds"), 129, 164, 123, 23, 13, BLUE)
    self.label(tr("Curvature 1.4 - 2896 x 10^-6/m (log)"), 255, 164, 273, 23, 13, DIM)

  def point(self, x, y):
    return rl.Vector2(self.rect.x + x*self.sx, self.rect.y + y*self.sy)

  def dynamics(self, report):
    version = report.get("evaluation_version")
    metric = self.metric if version == 3 or (version == 2 and self.metric < 3) else 0
    if version in (2, 3):
      name = (tr("All points"), tr("Paired"), tr("Maneuvers"), "V2 / V3")[metric]
      self.button("metric", name + "  >", 8, 44, 136, 31)
    else:
      self.label(tr("Points"), 8, 44, 136, 31, color=DIM)
    labels = (("steady", tr("Steady")), ("building", tr("Building")), ("from_center", tr("From center")),
              ("returning", tr("Returning")), ("reversing", tr("Reversal")), ("center", tr("Center")), ("settling", tr("Settling")))
    columns = (("n", DIM), (tr("Zero"), DIM), (tr("Model"), BLUE), (tr("Static"), AMBER), (tr("Dynamic"), MINT))
    if metric == 3:
      columns = (("n", DIM), (tr("Zero"), DIM), (tr("Frozen"), BLUE), ("V2", AMBER), ("V3", MINT))
    table = (self.trip, metric)
    if table not in self.tables:
      self.tables[table] = [comparison_row(report, phase, metric) for phase, _ in labels]
    for i, (name, color) in enumerate(columns):
      self.label(name, 146 + i*76, 44, 76, 30, 14, color)
    for idx, ((_, name), row) in enumerate(zip(labels, self.tables[table], strict=True)):
      y = 76 + 16*idx
      self.label(name, 10, y, 132, 16, 13, align="left")
      for i, value in enumerate(row):
        self.label(value, 146 + i*76, y, 76, 16, 13, columns[i][1])

  def quality(self, report):
    cells = [c for row in report["cells"] for c in row]
    used = sum(c["episodes"] > 0 for c in cells)
    confidence = sum(c["confidence"] > 0 and c.get("trips", 0) >= 2 for c in cells)
    self.label(tr("Cells with observations"), 10, 48, 240, 24, 15, DIM)
    self.label(tr("Multi-trip support"), 271, 48, 254, 24, 15, DIM)
    for x, n in ((10, used), (271, confidence)):
      self.label(f"{n} / 84", x, 73, 240, 26, 19, MINT, True)
      rl.draw_rectangle_rec(self.box(x, 101, 240, 4), CARD)
      if n:
        rl.draw_rectangle_rec(self.box(x, 101, 240*n/84, 4), MINT)
    rejected = {key: n for key, n in report["rejected"].items() if key not in ("cache_reset", "outlier_episode", "clock")}
    self.label(tr("Accepted") + f"  {int(report['accepted'])}", 8, 111, 240, 25, 16, MINT)
    self.label(tr("Excluded") + f"  {int(sum(rejected.values()))}", 271, 111, 250, 25, 16, AMBER)
    causes = {"roll": tr("Roll"), "ratio": tr("Steering ratio"), "stiffness": tr("Stiffness"),
              "geometry": tr("Roll or geometry"), "speed": tr("Speed range"), "override": tr("Steering input"),
              "indicator": tr("Turn signal"), "inactive": tr("Inactive"), "inactive_or_saturated": tr("Inactive or limited"),
              "envelope": tr("Outside range"), "history": tr("Missing history"), "stale": tr("Stale data")}
    for i, (key, count) in enumerate(sorted(rejected.items(), key=lambda item: -item[1])[:4]):
      cause = tr("Recovery time") if key.startswith("buffer_") else causes.get(key, key)
      self.label(f"{cause}  {int(count)}", 8+262*(i % 2), 139+23*(i//2), 254, 22, 14, DIM)
