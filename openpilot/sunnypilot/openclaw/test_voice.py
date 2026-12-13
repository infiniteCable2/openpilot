import base64
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from openpilot.sunnypilot.openclaw.pairing import TALK_SCOPES, connect_params, identity
from openpilot.sunnypilot.openclaw.talk import SESSION_KEY, Talk
from openpilot.sunnypilot.openclaw.test_node import Parameters
from openpilot.sunnypilot.openclaw.voice import Assistant, FRAME_BYTES, NOVA, SIGNAL, STATUS, STOP
from openpilot.sunnypilot.openclaw.voice_session import run_voice


HELLO = {"type": "hello-ok", "protocol": 4, "auth": {"role": "operator", "scopes": list(TALK_SCOPES)}}
AUDIO = {"inputEncoding": "pcm16", "inputSampleRateHz": 16000, "outputEncoding": "pcm16", "outputSampleRateHz": 24000,
         "supportsInputEnd": True, "inputEndMode": "client"}


class Memory(Parameters):
  def remove(self, key):
    self.pop(key, None)


class TestVoice(unittest.TestCase):
  def setUp(self):
    self.sent = []
    self.detector = Mock()
    self.speaker = Mock()
    self.talk = Talk(self.send, self.speaker)
    self.talk.accept(HELLO)
    self.mem = Memory()
    self.assistant = Assistant(self.talk, self.mem, wake=True)
    self.now = 2_000_000_000

  def send(self, method, args):
    self.sent.append((method, args))
    return str(len(self.sent))

  def frame(self, bits=0, tap="", alert=False, permitted=True, delay=0):
    self.now += 50_000_000
    if tap:
      self.mem[SIGNAL] = f"{self.now}:{tap}"
    msg = SimpleNamespace(valid=True, logMonoTime=self.now-delay, rawAudioData=SimpleNamespace(sampleRate=16000, data=bytes(FRAME_BYTES)))
    self.detector.detect.return_value = bits
    return self.assistant.frame(msg, self.detector, permitted=permitted, alert=alert, now=self.now)

  def reply(self, key, **body):
    self.talk.receive({"type": "res", "id": key, "ok": True, "payload": body})

  def speak(self, session="turn"):
    self.talk.receive({"type": "event", "event": "talk.event", "payload": {
      "sessionId": session, "type": "audio", "audioBase64": "AAA="}})

  def test_separate_roles_and_scopes(self):
    with tempfile.TemporaryDirectory() as tmp:
      keys = identity(Path(tmp))
      profile = {"deviceToken": "sensor", "operatorToken": "talk"}
      hello = connect_params(profile, "n", 111, keys, [], operator=True)
      self.assertEqual(hello["auth"], {"deviceToken": "talk"})
      self.assertNotIn("commands", hello)
      proof = hello["device"]
      keys[0].public_key().verify(base64.urlsafe_b64decode(proof["signature"] + "=="),
        f"v3|{proof['id']}|node-host|node|operator|operator.read,operator.talk|111|talk|n|linux|comma-4".encode())
      for invalid in ({"deviceToken": "sensor"}, {"deviceToken": "sensor", "operatorToken": "sensor"}):
        with self.assertRaises(ValueError):
          connect_params(invalid, "n", 111, keys, [], operator=True)
      self.assertEqual(connect_params(profile, "n", 111, keys, [])["auth"], {"deviceToken": "sensor"})
    for bad in (["operator.read"], [*TALK_SCOPES, "operator.write"], ["operator.talk"] * 2):
      with self.assertRaises(ValueError):
        Talk(self.send, self.speaker).accept(HELLO | {"auth": {"role": "operator", "scopes": bad}})

  def test_voice_disabled_or_no_operator_never_opens_connection(self):
    with patch("websocket.create_connection") as connect:
      run_voice(Parameters(), self.mem, {"operatorToken": "unused"}, None, Path("."), self.speaker, None)
      run_voice(Parameters(ICOpenClawAssistant=True), self.mem, {"deviceToken": "sensor"}, None, Path("."), self.speaker, None)
      connect.assert_not_called()

  def test_local_wake_manual_end_stop_during_playback(self):
    self.frame(STOP)
    self.assertFalse(self.sent)
    self.frame(NOVA)
    self.assertEqual(self.sent[0][1]["sessionKey"], SESSION_KEY)
    self.frame()
    self.assertEqual(len(self.sent), 1)
    self.reply("1", sessionId="turn", readyMark="ready", audio=AUDIO)
    self.assertEqual(self.sent[-1][0], "talk.session.acknowledgeMark")
    self.reply("2")
    self.frame(tap="finish")
    self.assertTrue(self.sent[-1][1]["endOfInput"])
    self.speak("wrong")
    self.speaker.enqueue.assert_not_called()
    self.speak()
    self.speaker.enqueue.assert_called_once_with(bytes(2))
    self.frame(STOP)
    self.assertFalse(self.talk.active)
    self.speaker.clear.assert_called_once()
    self.assertEqual(self.sent[-1], ("talk.session.close", {"sessionId": "turn"}))
    self.speak()
    self.frame(NOVA)
    self.assertFalse(self.talk.active)
    self.speaker.enqueue.assert_called_once()

  def test_button_mode_and_late_create(self):
    self.assistant.wake = False
    self.mem[SIGNAL] = "1:start"
    self.frame(NOVA)
    self.assertFalse(self.sent)
    self.detector.detect.assert_not_called()
    self.frame(tap="start")
    self.frame(STOP)
    self.reply("1", sessionId="late", readyMark="ready", audio=AUDIO)
    self.assertEqual([x[0] for x in self.sent], ["talk.session.create", "talk.session.close"])

  def test_alert_revocation_and_frame_gaps_abort(self):
    for reason in ({"alert": True}, {"permitted": False}, {"delay": 160_000_000}):
      self.setUp()
      self.frame(NOVA)
      self.frame()
      self.assertFalse(self.frame(**reason))
      self.assertFalse(self.talk.active)
      self.assertFalse(self.talk.buffer)
      self.assertNotIn(STATUS, self.mem)

  def test_bad_audio_contract_never_sends_samples(self):
    self.frame(NOVA)
    self.frame()
    self.reply("1", sessionId="wrong", readyMark="ready", audio=AUDIO | {"inputEndMode": "server"})
    self.assertFalse(self.talk.active)
    self.assertEqual([x[0] for x in self.sent], ["talk.session.create", "talk.session.close"])
