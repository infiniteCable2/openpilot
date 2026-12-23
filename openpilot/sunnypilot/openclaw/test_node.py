import base64
import hashlib
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from openpilot.sunnypilot.openclaw import node
from openpilot.sunnypilot.openclaw.pairing import connect_params, decode_setup, identity, save_profile
from openpilot.sunnypilot.openclaw.sensors import gnss_result, ReadingError


class Parameters(dict):
  def get_bool(self, key):
    return self.get(key) is True

  def put(self, key, value):
    self[key] = value


def setup_code(**changes):
  data = {"url": "wss://gateway.example", "bootstrapToken": "synthetic", **changes}
  return base64.urlsafe_b64encode(json.dumps(data).encode()).decode().rstrip("=")


class NodeTests(unittest.TestCase):
  def test_gateway_startup_is_not_a_pairing_failure(self):
    profile = {"url": "wss://gateway.example", "deviceToken": "synthetic"}
    challenge = {"type": "event", "event": "connect.challenge", "payload": {"nonce": "challenge"}}
    unavailable = {"code": "UNAVAILABLE", "details": {"reason": "startup-sidecars"}, "message": "untrusted"}
    refusal = {"type": "res", "id": "test", "ok": False, "error": unavailable}
    with tempfile.TemporaryDirectory() as tmp, patch.object(node.uuid, "uuid4", return_value="test"):
      root = Path(tmp)
      keys = identity(root)
      save_profile(root, profile)
      for reply, code in ((refusal, "UNAVAILABLE"), (refusal | {"error": {"code": "FORBIDDEN"}}, "PAIRING"),
                          (refusal | {"id": "other"}, "PAIRING"), (refusal | {"error": None}, "PAIRING")):
        with self.subTest(reply=reply), patch("websocket.create_connection") as connect:
          ws = connect.return_value
          ws.getstatus.return_value = 101
          ws.recv.side_effect = [json.dumps(challenge), json.dumps(reply)]
          with self.assertRaises(ReadingError) as failure:
            node.session(Parameters(ICOpenClawNode=True), root, profile, keys)
          self.assertEqual(failure.exception.code, code)
          self.assertNotIn("untrusted", str(failure.exception))
          if code == "UNAVAILABLE":
            self.assertEqual(str(failure.exception), "Gateway temporarily unavailable")
          connect.assert_called_once()
          ws.send.assert_called_once()
          self.assertEqual(json.loads((root / "pairing.json").read_bytes()), profile)

  def test_prehello_events_do_not_replace_the_matching_response(self):
    event = {"type": "event", "event": "voicewake.changed"}
    challenge = {"type": "event", "event": "connect.challenge", "payload": {"nonce": "challenge"}}
    hello = {"type": "res", "id": "test", "ok": True, "payload": {
      "type": "hello-ok", "protocol": 4, "auth": {"role": "node", "scopes": [], "deviceToken": "issued"}}}
    with tempfile.TemporaryDirectory() as tmp, patch.object(node.uuid, "uuid4", return_value="test"):
      keys = identity(Path(tmp))
      for invalid in ([challenge], [event] * 17, [hello | {"id": "other"}], [hello | {"ok": False}],
                      [{"type": "event"}], [{"type": "req", "method": "node.invoke"}]):
        with self.subTest(invalid=invalid):
          ws = Mock()
          ws.getstatus.return_value = 101
          ws.recv.side_effect = [json.dumps(frame) for frame in [challenge, *invalid, hello]]
          with self.assertRaises((ValueError, ReadingError)):
            node.handshake(ws, decode_setup(setup_code()), keys, [], lambda: True)
          ws.send.assert_called_once()

  def test_setup_and_persisted_device_identity(self):
    with tempfile.TemporaryDirectory() as tmp:
      root = Path(tmp)
      profile = decode_setup(setup_code())
      with self.assertRaises(ValueError):
        save_profile(root, profile)
      self.assertFalse((root / "pairing.json").exists())
      keys = identity(root)
      proof = connect_params(profile, "sample", 123, keys, [node.LOCATION])
      device = hashlib.sha256(keys[1]).hexdigest()
      self.assertEqual(keys[1], identity(root)[1])
      self.assertEqual(proof["device"]["id"], device)
      signature = base64.urlsafe_b64decode(proof["device"]["signature"] + "==")
      keys[0].public_key().verify(signature, f"v3|{device}|node-host|node|node||123|synthetic|sample|linux|comma-4".encode())
      save_profile(root, {"deviceToken": "issued"})
      with self.assertRaises(ValueError):
        save_profile(root, profile, expected=profile)
      for name in ("pairing.json", "device.key"):
        self.assertEqual((root / name).stat().st_mode & 0o777, 0o600)

  def test_invalid_or_expired_setup(self):
    for code in (setup_code(url="ws://example.org"), setup_code(url="wss://user@example.org"),
                 setup_code(expiresAtMs=1), setup_code(tlsFingerprint="short"), "bad!"):
      with self.subTest(code=code), self.assertRaises(ValueError):
        decode_setup(code)

  def test_rejected_handshake_preserves_previous_pairing(self):
    profile = decode_setup(setup_code())
    with tempfile.TemporaryDirectory() as tmp:
      root = Path(tmp)
      keys = identity(root)
      save_profile(root, {"deviceToken": "previous"})
      for change in ({"role": "operator"}, {"scopes": ["operator.read"]}, {"deviceTokens": [{}]}, {"operatorToken": "extra"},
                     {"deviceToken": None}, {"deviceToken": "synthetic"}, {"expired": True}):
        with self.subTest(change=change), patch("websocket.create_connection") as connect:
          ws = connect.return_value
          ws.getstatus.return_value = 101
          auth = {"role": "node", "scopes": [], "deviceToken": "new"} | change
          ws.recv.side_effect = [
            json.dumps({"type": "event", "event": "connect.challenge", "payload": {"nonce": "challenge"}}),
            json.dumps({"type": "res", "id": "test", "ok": True, "payload": {"type": "hello-ok", "protocol": 4, "auth": auth}}),
          ]
          valid = Mock(side_effect=[True, True, "expired" not in change])
          with patch.object(node.uuid, "uuid4", return_value="test"), self.assertRaises((ValueError, ReadingError)):
            node.enroll(root, profile, keys, [], valid)
          connect.assert_called_once()
          ws.send.assert_called_once()
          self.assertEqual(json.loads((root / "pairing.json").read_bytes()), {"deviceToken": "previous"})

  def test_revoked_node_reconnect_cannot_enroll_or_gain_operator(self):
    profile = {"url": "wss://gateway.example", "deviceToken": "synthetic"}
    params = Parameters(ICOpenClawNode=True)
    with tempfile.TemporaryDirectory() as tmp:
      root = Path(tmp)
      keys = identity(root)
      save_profile(root, profile)
      for response in ({"ok": False}, {"ok": True, "payload": {"type": "hello-ok", "protocol": 4,
                                                               "auth": {"role": "node", "scopes": [], "deviceTokens": [{}]}}}):
        with self.subTest(response=response), patch("websocket.create_connection") as connect, patch.object(node.uuid, "uuid4", return_value="test"):
          ws = connect.return_value
          ws.getstatus.return_value = 101
          ws.recv.side_effect = [
            json.dumps({"type": "event", "event": "connect.challenge", "payload": {"nonce": "challenge"}}),
            json.dumps({"type": "res", "id": "test", **response}),
          ]
          with self.assertRaises(ReadingError):
            node.session(params, root, profile, keys)
          connect.assert_called_once()
          ws.send.assert_called_once()
          request = json.loads(ws.send.call_args.args[0])["params"]
          self.assertEqual((request["role"], request["scopes"], request["commands"]), ("node", [], []))
          self.assertEqual(request["auth"], {"deviceToken": "synthetic"})
          self.assertEqual(json.loads((root / "pairing.json").read_bytes()), profile)
          self.assertNotEqual(params.get("ICOpenClawStatus"), "Connected")

  def test_precise_fix_and_stale_or_invalid_data(self):
    fix = SimpleNamespace(latitude=1.0, longitude=2.0, horizontalAccuracy=5.5, unixTimestampMillis=100000, hasFix=True)
    self.assertEqual(gnss_result(fix, 100010, 99999)["accuracyMeters"], 5.5)
    for updates in ({"unixTimestampMillis": 1}, {"horizontalAccuracy": float("nan")}, {"latitude": 93}, {"hasFix": False}):
      with self.subTest(updates=updates), self.assertRaises(ReadingError):
        gnss_result(SimpleNamespace(**(vars(fix) | updates)), 100010, 99999)

  def test_grants_and_wrong_target(self):
    params = Parameters(ICOpenClawNode=True, ICOpenClawLocation=True)
    advertised = node.commands(params)
    self.assertEqual(advertised, ["comma.location.v1"])
    msg = {"id": "request", "nodeId": "unit", "command": node.LOCATION}
    with self.assertRaises(ValueError):
      node.invoke(msg, "different-unit", advertised, params)
    for command in ("system.run", "camera.snap", "camera.list", "location.get", "can"):
      self.assertFalse(node.invoke(msg | {"command": command}, "unit", advertised, params)["ok"])
    def revoke(*_):
      params["ICOpenClawLocation"] = False
      return {"lat": 1}
    with patch.object(node, "handle", side_effect=revoke):
      reply = node.invoke(msg, "unit", advertised, params)
      self.assertEqual(reply["error"]["code"], "NOT_ENABLED")
      self.assertNotIn("payloadJSON", reply)

  def test_camera_sources_and_cabin_permissions(self):
    params = Parameters(ICOpenClawNode=True, ICOpenClawCamera=True, ICOpenClawCabin=True, RecordFront=False)
    msg = {"id": "r", "nodeId": "unit", "command": node.MANAGED_SNAPSHOT}
    self.assertNotIn("camera.snap", node.commands(params))
    self.assertNotIn(node.MANAGED_SNAPSHOT, node.commands(params))
    self.assertFalse(node.invoke(msg, "unit", node.commands(params), params)["ok"])
    direct = node.invoke(msg | {"command": "camera.snap"}, "unit", ["camera.snap"], params)
    self.assertEqual(direct["error"]["code"], "NOT_ENABLED")
    from openpilot.sunnypilot.openclaw import sensors
    def fake_camera(key, streams, *_):
      if key not in streams:
        raise ReadingError("CAMERA_UNAVAILABLE", "Camera offline")
      return {"id": key}
    with (
      patch.object(sensors, "camera_sources", side_effect=lambda cabin: {"road": 1, **({"cabin": 2} if cabin else {})}),
      patch.object(sensors, "camera", side_effect=fake_camera),
    ):
      def snap(args):
        # Exercise the separate bench handler without advertising image access on the node.
        return node.invoke(msg | {"paramsJSON": json.dumps(args)}, "unit", [node.MANAGED_SNAPSHOT], params)
      self.assertTrue(snap({"deviceId": "road", "format": "jpg", "quality": 0.95, "maxWidth": 1600})["ok"])
      self.assertFalse(snap({"facing": "front"})["ok"])
      params["RecordFront"] = True
      self.assertEqual(json.loads(snap({"deviceId": "cabin"})["payloadJSON"]), {"id": "cabin"})


  def test_cabin_revocation_during_managed_camera_read(self):
    p = Parameters(ICOpenClawNode=True, ICOpenClawCamera=True, ICOpenClawCabin=True, RecordFront=True)
    announced = [node.CAMERAS, node.MANAGED_SNAPSHOT]
    for cmd in (node.MANAGED_SNAPSHOT, node.CAMERAS):
      p["ICOpenClawCabin"] = True
      def read(native, args, params):
        params["ICOpenClawCabin"] = False
        if native == "camera.snap":
          return {"base64": "fixture"}
        self.assertEqual(native, "camera.list")
        return {"devices": [{"id": "road"}, {"id": "cabin"}]}
      with patch.object(node, "handle", side_effect=read):
        payload = {"id": "test", "nodeId": "unit", "command": cmd,
                   "paramsJSON": json.dumps({"deviceId": "cabin"} if cmd == node.MANAGED_SNAPSHOT else {})}
        result = node.invoke(payload, "unit", announced, p)
        if cmd == node.MANAGED_SNAPSHOT:
          self.assertEqual(result["error"]["code"], "NOT_ENABLED")
          self.assertNotIn("payloadJSON", result)
        else:
          self.assertEqual(json.loads(result["payloadJSON"]), {"devices": [{"id": "road"}]})


if __name__ == "__main__":
  unittest.main()
