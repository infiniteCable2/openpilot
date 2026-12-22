"""Stand-only entry point. Production registration waits for audio arbitration and explicit Talk provisioning."""
from contextlib import closing
from pathlib import Path
import select
import ssl
import time

from openpilot.sunnypilot.openclaw.node import recv_connect_reply, recv_json, request, verify_gateway
from openpilot.sunnypilot.openclaw.pairing import connect_params
from openpilot.sunnypilot.openclaw.talk import Talk
from openpilot.sunnypilot.openclaw.voice import Assistant, Keywords


def authenticate(ws, profile, keys, speaker):
  verify_gateway(ws, profile)
  frame = recv_json(ws)
  if frame.get("type") != "event" or frame.get("event") != "connect.challenge":
    raise ValueError("Missing gateway challenge")
  config = connect_params(profile, frame["payload"]["nonce"], time.time_ns() // 1_000_000, keys, [], operator=True)
  code = request(ws, "connect", config)
  reply = recv_connect_reply(ws)
  if reply.get("type") != "res" or reply.get("id") != code or not reply.get("ok"):
    raise ValueError("Talk authorization failed")
  relay = Talk(lambda method, args: request(ws, method, args), speaker)
  relay.accept(reply["payload"])
  return relay


def run_voice(params, mem, profile, keys, models: Path, speaker, stop):
  """One continuous onroad stream. No automatic reconnect, credential collection or remote start."""
  if not params.get_bool("ICOpenClawAssistant") or not profile.get("operatorToken"):
    return
  from websocket import create_connection
  from openpilot.cereal import messaging

  if not profile["url"].startswith("wss://"):
    raise ValueError("Talk requires a TLS gateway")
  wake = params.get_bool("ICOpenClawWakeWord")
  with closing(create_connection(profile["url"], timeout=8, redirect_limit=0, sslopt={"context": ssl.create_default_context()})) as ws:
    talk = authenticate(ws, profile, keys, speaker)
    control = Assistant(talk, mem, wake)
    try:
      ws.settimeout(0.15)
      with closing(Keywords(Path(__file__).parent / "keywords" / "comma-keywords", models, wake)) as detector:
        # Keep the socket owner independent of sensor RPCs. No backlog before a local start.
        sm = messaging.SubMaster(["deviceState", "selfdriveState"])
        mic = messaging.sub_sock("rawAudioData", timeout=150)
        check_at = 0.
        while not stop.is_set():
          frame = messaging.recv_one(mic)
          sm.update(0)
          now = time.monotonic()
          if now >= check_at:
            if not params.get_bool("ICOpenClawAssistant") or params.get_bool("ICOpenClawWakeWord") != wake:
              return
            check_at = now + 0.25
          if frame is None or detector.process.poll() is not None:
            return
          if not all(sm.valid[k] and sm.seen[k] for k in ("deviceState", "selfdriveState")):
            if not control.last_frame:
              continue
            return
          drive = sm["selfdriveState"]
          if not sm["deviceState"].started or now - sm.logMonoTime["deviceState"] / 1e9 > 1.5 or now - sm.logMonoTime["selfdriveState"] / 1e9 > 0.3:
            return
          if str(drive.alertSound) != "none" or str(drive.alertSize) != "none":
            return
          was_active = talk.active
          if not control.frame(frame, detector, permitted=True, alert=False):
            return
          for _ in range(12):
            if not isinstance(ws.sock, ssl.SSLSocket):
              return
            if not ws.sock.pending() and not select.select([ws.sock], [], [], 0)[0]:
              break
            talk.receive(recv_json(ws))
          if was_active and not talk.active and not wake:
            # A new manual capture must not inherit the previous stop detector's context.
            detector.restart()
    finally:
      control.close()
