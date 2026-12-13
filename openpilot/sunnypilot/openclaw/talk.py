"""Protocol-4 Talk adapter for an independently approved operator connection.

No sensor command can create a Talk turn. The transport owner must supply a
nonblocking request writer and an interruptible, warning-aware output sink.
"""
import base64
import time
import uuid

from openpilot.sunnypilot.openclaw.pairing import TALK_SCOPES
from openpilot.sunnypilot.openclaw.voice import FRAME_BYTES

SESSION_KEY = "agent:steffen:voice:comma4"


class Talk:
  def __init__(self, send, speaker):
    self.send = send
    self.speaker = speaker
    self.ready = self.active = self.recording = False
    self.session = self.create_id = self.mark_id = self.capture = ""
    self.deadline = 0.
    self.buffer = bytearray()
    self.pending = set()
    self.ended = False

  def accept(self, hello):
    auth = hello.get("auth", {})
    scopes = auth.get("scopes", [])
    if (hello.get("type") != "hello-ok" or hello.get("protocol") != 4 or auth.get("role") != "operator" or
        len(scopes) != len(TALK_SCOPES) or set(scopes) != set(TALK_SCOPES) or auth.get("deviceTokens")):
      raise ValueError("Unexpected Talk grant")
    self.ready = True

  def start(self):
    if not self.ready or self.active or self.create_id:
      return
    self.create_id = self.send("talk.session.create", {"mode": "stt-tts", "transport": "gateway-relay",
                               "brain": "agent-consult", "sessionKey": SESSION_KEY, "capabilities": ["activity-v1", "input-end"]})
    self.ended = False
    self.active = self.recording = True
    self.capture = uuid.uuid4().hex
    self.deadline = time.monotonic() + 15

  def cancel(self):
    # Fence late replies and silence local playback before any network operation.
    session, self.session = self.session, ""
    self.active = self.recording = False
    self.buffer.clear()
    self.mark_id = self.capture = ""
    self.pending.clear()
    self.speaker.clear()
    if session:
      self.send("talk.session.close", {"sessionId": session})

  def input(self, pcm):
    if not self.active:
      return
    if time.monotonic() >= self.deadline or (self.ended and self.speaker.idle()):
      self.cancel()
      return
    if not self.recording:
      return
    if len(pcm) != FRAME_BYTES or len(self.buffer) >= 2 * 32000:
      self.cancel()
      return
    self.buffer.extend(pcm)
    if len(self.buffer) >= 2 * FRAME_BYTES:
      self.flush()

  def finish(self):
    if self.recording:
      self.recording = False
      self.deadline = time.monotonic() + 45
      self.flush()

  def flush(self):
    if not self.session or self.mark_id:
      return
    while self.buffer or not self.recording:
      if len(self.pending) >= 20:
        self.cancel()
        return
      chunk = self.buffer[:3200]
      del self.buffer[:3200]
      args = {"sessionId": self.session, "captureId": self.capture, "audioBase64": base64.b64encode(chunk).decode()}
      last = not self.recording and not self.buffer
      if last:
        args["endOfInput"] = True
      self.pending.add(self.send("talk.session.appendAudio", args))
      if last:
        break

  def receive(self, frame):
    if not self.ready:
      return
    if frame.get("type") == "res":
      key = frame.get("id")
      if not key:
        return
      if key == self.create_id:
        self.create_id = ""
        body = frame.get("payload") or {}
        self.session = body.get("sessionId", "")
        audio = body.get("audio", {})
        if (not self.active or not frame.get("ok") or not self.session or not body.get("readyMark") or
            audio.get("inputEncoding") != "pcm16" or audio.get("inputSampleRateHz") != 16000 or
            audio.get("outputEncoding") != "pcm16" or audio.get("outputSampleRateHz") != 24000 or
            audio.get("supportsInputEnd") is not True or audio.get("inputEndMode") != "client"):
          self.cancel()
          return
        self.mark_id = self.send("talk.session.acknowledgeMark", {"sessionId": self.session, "markName": body["readyMark"]})
      elif key == self.mark_id:
        self.mark_id = ""
        if not frame.get("ok"):
          self.cancel()
        elif self.buffer or not self.recording:
          self.flush()
      elif key in self.pending:
        self.pending.remove(key)
        if not frame.get("ok"):
          self.cancel()
      return
    if frame.get("type") != "event" or frame.get("event") != "talk.event" or not self.active or not self.session:
      return
    event = frame.get("payload") or {}
    if event.get("sessionId") != self.session:
      return
    kind = event.get("type")
    if kind == "audio" and not self.recording and not self.mark_id:
      encoded = event.get("audioBase64", "")
      try:
        pcm = base64.b64decode(encoded, validate=True) if 0 < len(encoded) <= 1280 else b""
      except (ValueError, TypeError):
        pcm = b""
      if not pcm or len(pcm) % 2 or not self.speaker.enqueue(pcm):
        self.cancel()
    elif kind == "event" and event.get("talkEvent", {}).get("type") == "turn.ended":
      self.ended = True
    elif kind == "clear":
      self.speaker.clear()
    elif kind == "close" or (kind == "event" and event.get("talkEvent", {}).get("type") == "session.error"):
      self.cancel()
