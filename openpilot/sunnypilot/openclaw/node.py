import contextlib
import hashlib
import importlib.util
import json
import os
import ssl
import time
import uuid

from openpilot.sunnypilot.openclaw.pairing import connect_params, identity, private_directory, save_profile
from openpilot.sunnypilot.openclaw.sensors import ReadingError, handle

CAMERA_ENCODER_AVAILABLE = importlib.util.find_spec("PIL") is not None
MANAGED_SNAPSHOT = "comma.camera.snapshot.v1"


def commands(params):
  if not params.get_bool("ICOpenClawNode"):
    return []
  result = ["location.get"] if params.get_bool("ICOpenClawLocation") else []
  if params.get_bool("ICOpenClawCamera") and CAMERA_ENCODER_AVAILABLE:
    result.extend(("camera.list", "camera.snap", MANAGED_SNAPSHOT))
  return result


def recv_json(ws):
  raw = ws.recv()
  if not isinstance(raw, str) or not 0 < len(raw) <= 64 * 1024:
    raise ValueError("Invalid gateway frame")
  frame = json.loads(raw)
  if not isinstance(frame, dict):
    raise ValueError("Invalid gateway frame")
  return frame


def request(ws, method, params):
  ident = str(uuid.uuid4())
  ws.send(json.dumps({"type": "req", "id": ident, "method": method, "params": params}, allow_nan=False))
  return ident


def invoke(payload, node_id, advertised, params):
  if not isinstance(payload, dict) or payload.get("nodeId") != node_id or not isinstance(payload.get("id"), str):
    raise ValueError("Invalid invocation envelope")
  result = {"id": payload["id"], "nodeId": node_id}
  try:
    command = payload.get("command")
    if command not in advertised or command not in commands(params):
      raise ReadingError("NOT_ENABLED", "Command is unavailable on this device")
    raw = payload.get("paramsJSON")
    args = {} if raw is None else json.loads(raw)
    if not isinstance(args, dict):
      raise ValueError("Expected parameters")
    local_command = "camera.snap" if command == MANAGED_SNAPSHOT else command
    value = handle(local_command, args, params)
    if command not in commands(params):
      raise ReadingError("NOT_ENABLED", "Permission changed during read")
    if local_command.startswith("camera.") and not (params.get_bool("ICOpenClawCabin") and params.get_bool("RecordFront")):
      if local_command == "camera.list":
        value["devices"] = [camera for camera in value["devices"] if camera["id"] != "cabin"]
      elif args.get("deviceId", "cabin" if args.get("facing") == "front" else "road") == "cabin":
        raise ReadingError("NOT_ENABLED", "Cabin camera permission changed during capture")
    return {**result, "ok": True, "payloadJSON": json.dumps(value, allow_nan=False)}
  except ReadingError as error:
    return {**result, "ok": False, "error": {"code": error.code, "message": str(error)}}
  except (ValueError, TypeError):
    return {**result, "ok": False, "error": {"code": "INVALID_REQUEST", "message": "Invalid read parameters"}}
  except Exception:
    return {**result, "ok": False, "error": {"code": "UNAVAILABLE", "message": "Local sensor read failed"}}


def session(params, directory, profile, keys):
  from websocket import create_connection

  advertised = commands(params)
  with contextlib.closing(create_connection(profile["url"], timeout=15, redirect_limit=0,
                                            sslopt={"context": ssl.create_default_context()})) as ws:
    if ws.getstatus() != 101:
      raise ValueError("Gateway refused upgrade")
    pin = profile.get("tlsFingerprint")
    if pin and hashlib.sha256(ws.sock.getpeercert(binary_form=True)).hexdigest() != pin:
      raise ssl.SSLError("TLS fingerprint mismatch")
    frame = recv_json(ws)
    if frame.get("type") != "event" or frame.get("event") != "connect.challenge":
      raise ValueError("Missing gateway challenge")
    config = connect_params(profile, frame["payload"]["nonce"], time.time_ns() // 1_000_000, keys, advertised)
    ident = request(ws, "connect", config)
    hello = recv_json(ws)
    if hello.get("type") != "res" or hello.get("id") != ident or not hello.get("ok"):
      raise ReadingError("PAIRING", "Gateway approval or new pairing required")
    body = hello["payload"]
    if body.get("type") != "hello-ok" or body.get("protocol") != 4:
      raise ValueError("Unexpected gateway protocol")
    token = body.get("auth", {}).get("deviceToken")
    if "bootstrapToken" in profile and not token:
      raise ReadingError("PAIRING", "Gateway did not issue a device credential")
    if isinstance(token, str) and token and token != profile.get("deviceToken"):
      updated = {k: v for k, v in profile.items() if k != "bootstrapToken"}
      updated["deviceToken"] = token
      save_profile(directory, updated, expected=profile)
    params.put("ICOpenClawStatus", "Connected")
    tick_ms = body.get("policy", {}).get("tickIntervalMs", 30000)
    ws.settimeout(min(120, max(15, 2 * tick_ms / 1000)))
    while advertised == commands(params) and params.get_bool("ICOpenClawNode"):
      frame = recv_json(ws)
      if frame.get("type") == "res" and frame.get("ok") is False:
        raise ReadingError("RESULT_REJECTED", "Gateway rejected a sensor result")
      if frame.get("type") == "event" and frame.get("event") == "node.invoke.request":
        answer = invoke(frame.get("payload"), config["device"]["id"], advertised, params)
        request(ws, "node.invoke.result", answer)


def main():
  from openpilot.common.params import Params
  params = Params()
  directory = private_directory()
  keys = identity(directory)
  os.nice(10)
  delay = 2
  while params.get_bool("ICOpenClawNode"):
    started = time.monotonic()
    try:
      profile = json.loads((directory / "pairing.json").read_bytes())
      params.put("ICOpenClawStatus", "Connecting")
      session(params, directory, profile, keys)
      delay = 2
      continue
    except FileNotFoundError:
      status = "Setup code required"
    except ReadingError as error:
      status = str(error)
    except ssl.SSLError:
      status = "Gateway certificate could not be verified"
    except Exception:
      status = "Gateway unavailable"
    params.put("ICOpenClawStatus", status)
    if time.monotonic() - started > 60:
      delay = 2
    time.sleep(delay)
    delay = min(60, delay * 2)


if __name__ == "__main__":
  main()
