import contextlib
import hashlib
import importlib.util
import json
import os
import ssl
import time
import uuid

from openpilot.sunnypilot.openclaw import vehicle
from openpilot.sunnypilot.openclaw.events import Observations
from openpilot.sunnypilot.openclaw.pairing import connect_params, identity, private_directory, save_profile
from openpilot.sunnypilot.openclaw.sensors import ReadingError, gps_reader, handle

CAMERA_ENCODER_AVAILABLE = importlib.util.find_spec("PIL") is not None
MANAGED_SNAPSHOT = "comma.camera.snapshot.v1"
LOCATION = "comma.location.v1"
CAMERAS = "comma.camera.list.v1"
SENSORS = {LOCATION: "location.get", CAMERAS: "camera.list", MANAGED_SNAPSHOT: "camera.snap"}


def permitted(command, params):
  if command in vehicle.COMMANDS:
    return vehicle.allowed(vehicle.COMMANDS[command], params)
  if command == LOCATION:
    return params.get_bool("ICOpenClawLocation")
  return command in (CAMERAS, MANAGED_SNAPSHOT) and CAMERA_ENCODER_AVAILABLE and params.get_bool("ICOpenClawCamera")


def commands(params, *, enrolling=False):
  if not enrolling and not params.get_bool("ICOpenClawNode"):
    return []
  result = [LOCATION] if permitted(LOCATION, params) else []
  if not result:
    gps_reader.cache_clear()
  if permitted(CAMERAS, params):
    # Status-only node, including reconnects. Camera metadata is not permission to send pixels.
    result.append(CAMERAS)
  result.extend(cmd for cmd, name in vehicle.COMMANDS.items() if vehicle.allowed(name, params))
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


def invoke(payload, node_id, advertised, params, observations=None):
  if not isinstance(payload, dict) or payload.get("nodeId") != node_id or not isinstance(payload.get("id"), str):
    raise ValueError("Invalid invocation envelope")
  result = {"id": payload["id"], "nodeId": node_id}
  try:
    command = payload.get("command")
    if command not in advertised or not params.get_bool("ICOpenClawNode") or not permitted(command, params):
      raise ReadingError("NOT_ENABLED", "Command is unavailable on this device")
    raw = payload.get("paramsJSON")
    args = {} if raw is None else json.loads(raw)
    if not isinstance(args, dict):
      raise ValueError("Expected parameters")
    local_command = SENSORS.get(command, command)
    if local_command in vehicle.COMMANDS:
      if args:
        raise ReadingError("INVALID_REQUEST", "Vehicle reads accept no parameters")
      name = vehicle.COMMANDS[local_command]
      if vehicle.READS[name][1]:
        value = vehicle.snapshot(name, params, observations)
      elif observations is not None:
        value = observations.read(name)
      else:
        raise ReadingError("UNAVAILABLE", "Observer is not running")
    else:
      value = handle(local_command, args, params)
    if not params.get_bool("ICOpenClawNode") or not permitted(command, params):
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


def verify_gateway(ws, profile):
  if ws.getstatus() != 101:
    raise ValueError("Gateway refused upgrade")
  pin = profile.get("tlsFingerprint")
  if pin:
    certificate = ws.sock.getpeercert(binary_form=True) if isinstance(ws.sock, ssl.SSLSocket) else None
    if not certificate or hashlib.sha256(certificate).hexdigest() != pin:
      raise ssl.SSLError("TLS fingerprint mismatch")


def recv_connect_reply(ws):
  """Ignore bounded, unsolicited snapshots until the connect response arrives."""
  for _ in range(17):
    frame = recv_json(ws)
    if frame.get("type") != "event":
      return frame
    event = frame.get("event")
    if not isinstance(event, str) or not event or event == "connect.challenge":
      raise ValueError("Invalid pre-hello event")
  raise ValueError("Missing connect response")


def handshake(ws, profile, keys, advertised, valid):
  verify_gateway(ws, profile)
  frame = recv_json(ws)
  if frame.get("type") != "event" or frame.get("event") != "connect.challenge":
    raise ValueError("Missing gateway challenge")
  if not valid():
    raise ValueError("Enrollment expired")
  config = connect_params(profile, frame["payload"]["nonce"], time.time_ns() // 1_000_000, keys, advertised)
  ident = request(ws, "connect", config)
  hello = recv_connect_reply(ws)
  correlated = hello.get("type") == "res" and hello.get("id") == ident
  if correlated and hello.get("ok") is False:
    error = hello.get("error")
    if isinstance(error, dict) and error.get("code") == "UNAVAILABLE":
      raise ReadingError("UNAVAILABLE", "Gateway temporarily unavailable")
  if not correlated or hello.get("ok") is not True:
    raise ReadingError("PAIRING", "Gateway approval or new pairing required")
  body = hello["payload"]
  if body.get("type") != "hello-ok" or body.get("protocol") != 4:
    raise ValueError("Unexpected gateway protocol")
  auth = body.get("auth", {})
  if auth.get("role") != "node" or auth.get("scopes") != [] or "deviceTokens" in auth or "operatorToken" in auth:
    raise ReadingError("PAIRING", "Unexpected node permissions")
  token = auth.get("deviceToken")
  if token is not None and (not isinstance(token, str) or not token or len(token) > 4096 or any(c in token for c in "|\r\n")):
    raise ValueError("Invalid node credential")
  return config, body, token


def enroll(directory, profile, keys, advertised, valid):
  """Redeem once. Never route a bootstrap token through the normal reconnect loop."""
  from websocket import create_connection

  if not valid():
    raise ValueError("Setup expired")
  with contextlib.closing(create_connection(profile["url"], timeout=8, redirect_limit=0,
                                            sslopt={"context": ssl.create_default_context()})) as ws:
    _, _, token = handshake(ws, profile, keys, advertised, valid)
    if not valid() or not token or token == profile["bootstrapToken"]:
      raise ValueError("No durable node credential")
    save_profile(directory, {"url": profile["url"], "deviceToken": token}, valid=valid)


def session(params, directory, profile, keys, observations=None):
  from websocket import create_connection

  if "bootstrapToken" in profile or not profile.get("deviceToken"):
    raise ReadingError("PAIRING", "New pairing required")
  advertised = commands(params)
  with contextlib.closing(create_connection(profile["url"], timeout=15, redirect_limit=0,
                                            sslopt={"context": ssl.create_default_context()})) as ws:
    config, body, token = handshake(ws, profile, keys, advertised, lambda: True)
    if token and token != profile["deviceToken"]:
      save_profile(directory, {**profile, "deviceToken": token}, expected=profile)
    params.put("ICOpenClawStatus", "Connected")
    tick_ms = body.get("policy", {}).get("tickIntervalMs", 30000)
    ws.settimeout(min(120, max(15, 2 * tick_ms / 1000)))
    # Check only the invoked scope at request time. Refresh the full catalog on ticks.
    while params.get_bool("ICOpenClawNode"):
      frame = recv_json(ws)
      if frame.get("event") == "tick" and advertised != commands(params):
        return
      if frame.get("type") == "res" and frame.get("ok") is False:
        raise ReadingError("RESULT_REJECTED", "Gateway rejected a sensor result")
      if frame.get("type") == "event" and frame.get("event") == "node.invoke.request":
        answer = invoke(frame.get("payload"), config["device"]["id"], advertised, params, observations)
        request(ws, "node.invoke.result", answer)


def main():
  from openpilot.common.params import Params
  params = Params()
  directory = private_directory()
  keys = identity(directory)
  os.nice(10)
  observations = Observations()
  worker = observations.start(params)
  try:
    serve(params, directory, keys, observations)
  finally:
    observations.stop.set()
    worker.join(timeout=2)


def serve(params, directory, keys, observations):
  delay = 2
  while params.get_bool("ICOpenClawNode"):
    started = time.monotonic()
    try:
      profile = json.loads((directory / "pairing.json").read_bytes())
      params.put("ICOpenClawStatus", "Connecting")
      session(params, directory, profile, keys, observations)
      delay = 2
      continue
    except FileNotFoundError:
      status = "Pair with Element"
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
