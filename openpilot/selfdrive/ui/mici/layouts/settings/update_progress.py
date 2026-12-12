from openpilot.system.ui.lib.multilang import tr
from openpilot.system.updated.progress import UpdatePhase


def format_update_progress(updater_state: str, progress: str) -> str:
  name, _, percent = progress.partition(":")
  try:
    phase = UpdatePhase(name)
    percentage = int(percent) if percent else None
  except ValueError:
    return updater_state

  if updater_state == "checking..." and phase == UpdatePhase.CHECK:
    title, step = tr("Checking update"), 1
  elif updater_state == "finalizing update..." and phase == UpdatePhase.FINALIZE:
    title, step = tr("Finalizing update"), 5
  elif updater_state == "downloading..." and phase not in (UpdatePhase.CHECK, UpdatePhase.FINALIZE):
    match phase:
      case UpdatePhase.FETCH | UpdatePhase.COUNT:
        title, step = tr("Preparing Git"), 2
      case UpdatePhase.COMPRESS:
        title, step = tr("Packing Git"), 2
      case UpdatePhase.RECEIVE:
        title, step = tr("Downloading Git"), 2
      case UpdatePhase.UNPACK:
        title, step = tr("Unpacking Git"), 2
      case UpdatePhase.RESOLVE:
        title, step = tr("Resolving deltas"), 2
      case UpdatePhase.APPLY:
        title, step = tr("Applying files"), 3
      case UpdatePhase.EXTRA:
        title, step = tr("Extra data"), 4
      case _:
        return updater_state
  else:
    return updater_state

  step_text = tr("Step {step}/{total}").format(step=step, total=5)
  if step == 2 and percentage is not None and 0 <= percentage <= 100:
    step_text = tr("{percent} % | {step}").format(percent=percentage, step=step_text)
  return f"{title}\n{step_text}"
