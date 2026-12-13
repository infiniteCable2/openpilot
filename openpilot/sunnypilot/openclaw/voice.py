"""Local-only voice controller. No microphone, network or audio work in the UI thread."""
import os
from pathlib import Path
import select
import subprocess
import time

FRAME_BYTES = 1600  # one 50 ms rawAudioData at 16 kHz, s16le mono
NOVA, STOP = 1, 2
SIGNAL = "ICOpenClawVoiceSignal"
STATUS = "ICOpenClawVoiceState"


class Keywords:
  """One continuous, offline stream. Recreate on discontinuity or permission change."""
  def __init__(self, binary: Path, models: Path, wake: bool):
    self.command = [str(binary), str(models), "both" if wake else "stop"]
    self.open()

  def open(self):
    self.process = subprocess.Popen(self.command,
                                    stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                    bufsize=0, env={"GOMAXPROCS": "1"})
    assert self.process.stdin is not None and self.process.stdout is not None
    self.input = self.process.stdin
    self.output = self.process.stdout
    os.set_blocking(self.input.fileno(), False)
    if not select.select([self.output], [], [], 2)[0] or self.output.read(1) != b"\x80":
      self.close()
      raise OSError("Keyword models unavailable")

  def restart(self):
    self.close()
    self.open()

  def detect(self, pcm: bytes) -> int:
    if len(pcm) != FRAME_BYTES or self.input.write(pcm) != FRAME_BYTES:
      raise OSError("Invalid or blocked keyword stream")
    if not select.select([self.output], [], [], 0.1)[0]:
      raise TimeoutError("Keyword worker stalled")
    result = self.output.read(1)
    if not result or result[0] > (NOVA | STOP):
      raise OSError("Invalid keyword response")
    return result[0]

  def close(self):
    self.input.close()
    self.output.close()
    if self.process.poll() is None:
      self.process.kill()
    self.process.wait()


def current(value, now, lifetime):
  """Timestamped, non-persistent UI mailbox; never replay a tap across sessions."""
  if not value:
    return ""
  stamp, _, state = value.partition(":")
  if not stamp.isascii() or not stamp.isdecimal() or len(stamp) > 20 or not 0 <= now - int(stamp) <= lifetime:
    return ""
  return state


class Assistant:
  """Runs on the audio owner. Only a local tap or wake decision can open a turn."""
  def __init__(self, talk, mem, wake=False):
    self.talk = talk
    self.mem = mem
    self.wake = wake
    self.last_signal = mem.get(SIGNAL)
    self.last_frame = 0
    self.published = ""
    self.refresh = 0
    self.next_trigger = {NOVA: 0, STOP: 0}

  def publish(self, state, now):
    if state != self.published or now >= self.refresh:
      self.mem.put(STATUS, f"{now}:{state}")
      self.published = state
      self.refresh = now + 500_000_000

  def close(self):
    try:
      self.talk.cancel()
    finally:
      self.mem.remove(STATUS)

  def frame(self, msg, detector, *, permitted, alert, now=None):
    now = time.monotonic_ns() if now is None else now
    if not permitted or alert or not self.talk.ready:
      self.close()
      return False
    audio = msg.rawAudioData
    if (not msg.valid or audio.sampleRate != 16000 or len(audio.data) != FRAME_BYTES or
        not 0 <= now - msg.logMonoTime <= 150_000_000 or
        (self.last_frame and not 0 < msg.logMonoTime - self.last_frame <= 95_000_000)):
      self.close()
      return False
    self.last_frame = msg.logMonoTime
    signal = self.mem.get(SIGNAL)
    tap = current(signal, now, 500_000_000) if signal != self.last_signal else ""
    self.last_signal = signal
    active = self.talk.active
    # In manual mode the microphone is only processed inside a locally opened turn.
    hits = detector.detect(audio.data) if (self.wake or active) and tap != "stop" else 0
    trigger = STOP if active else NOVA
    detected = hits & trigger and now >= self.next_trigger[trigger]
    if detected:
      # Techo5: 300 ms peak tracking + 800 ms refractory period, without resetting inference.
      self.next_trigger[trigger] = now + 1_100_000_000
    if active:
      if detected or tap == "stop":
        self.talk.cancel()
      elif tap == "finish" and self.talk.recording:
        self.talk.finish()
      else:
        self.talk.input(audio.data)
    elif tap == "start" or (self.wake and detected and not (hits & STOP)):
      self.talk.start()
    if active and not self.talk.active:
      self.next_trigger[NOVA] = now + 1_100_000_000
    state = "recording" if self.talk.recording else "active" if self.talk.active else "wake" if self.wake else "idle"
    self.publish(state, now)
    return True
