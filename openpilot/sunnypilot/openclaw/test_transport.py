import base64
from contextlib import closing
import hashlib
import io
import json
import os
import ssl
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from openpilot.sunnypilot.openclaw import node, sensors, voice_session
from openpilot.sunnypilot.openclaw.pairing import identity
from openpilot.sunnypilot.openclaw.test_enrollment import element_loopback
from openpilot.sunnypilot.openclaw.test_node import Parameters


class TransportTests(unittest.TestCase):
  def test_bootstrap_then_resume_over_tls(self):
    from websockets.sync.server import serve
    with tempfile.TemporaryDirectory() as dirname:
      root = Path(dirname)
      cert, key = root / "localhost.crt", root / "localhost.key"
      subprocess.run(["openssl", "req", "-x509", "-nodes", "-newkey", "rsa:2048", "-keyout", str(key),
                      "-out", str(cert), "-days", "1", "-subj", "/CN=localhost", "-addext",
                      "subjectAltName=IP:127.0.0.1"], check=True, capture_output=True)
      ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
      ctx.load_cert_chain(cert, key)
      keys = identity(root)
      device = hashlib.sha256(keys[1]).hexdigest()
      params = Parameters(ICOpenClawNode=True, ICOpenClawLocation=True, ICOpenClawVehicle=True, ICOpenClawCamera=True)
      calls, errors = [], []

      def gateway(ws):
        try:
          ws.send(json.dumps({"type": "event", "event": "connect.challenge", "payload": {"nonce": "local-test"}}))
          req = json.loads(ws.recv(timeout=5))
          connect = req["params"]
          # A gateway can deliver connection snapshots before hello-ok.
          for event in ("voicewake.changed", "voicewake.routing.changed"):
            ws.send(json.dumps({"type": "event", "event": event, "payload": {}}))
          if connect["role"] == "operator":
            self.assertEqual(len(calls), 2)
            self.assertEqual(connect["auth"], {"deviceToken": "separate-talk"})
            self.assertEqual(connect["scopes"], ["operator.read", "operator.talk"])
            self.assertEqual(connect["device"]["id"], device)
            self.assertNotIn("commands", connect)
            ws.send(json.dumps({"type": "res", "id": req["id"], "ok": True, "payload": {
              "type": "hello-ok", "protocol": 4, "auth": {"role": "operator", "scopes": connect["scopes"]}}}))
            create = json.loads(ws.recv(timeout=5))
            self.assertEqual(create["method"], "talk.session.create")
            self.assertEqual(create["params"]["sessionKey"], "agent:steffen:voice:comma4")
            calls.append("talk")
            ws.send(json.dumps({"type": "res", "id": create["id"], "ok": False}))
            return
          expected = {"bootstrapToken": "first"} if not calls else {"deviceToken": "issued"}
          self.assertEqual(connect["auth"], expected)
          self.assertEqual((connect["role"], connect["scopes"]), ("node", []))
          self.assertNotIn(node.MANAGED_SNAPSHOT, connect["commands"])
          self.assertEqual(connect["device"]["id"], device)
          timestamp = connect["device"]["signedAt"]
          secret = next(iter(expected.values()))
          proof = f"v3|{device}|node-host|node|node||{timestamp}|{secret}|local-test|linux|comma-4"
          keys[0].public_key().verify(base64.urlsafe_b64decode(connect["device"]["signature"] + "=="), proof.encode())
          ws.send(json.dumps({"type": "res", "id": req["id"], "ok": True, "payload": {
            "type": "hello-ok", "protocol": 4, "auth": {"deviceToken": "issued", "role": "node", "scopes": []}}}))
          self.assertIn("comma.vehicle_status.v1", connect["commands"])
          self.assertNotIn("comma.driver_monitoring.v1", connect["commands"])
          if "bootstrapToken" in expected:
            calls.append(expected)
            return
          for command, ok in [("comma.location.v1", True), ("comma.vehicle_status.v1", True), (node.MANAGED_SNAPSHOT, False), ("system.run", False)]:
            ws.send(json.dumps({"type": "event", "event": "node.invoke.request", "payload": {
              "id": "test-invoke", "nodeId": device, "command": command}}))
            result = json.loads(ws.recv(timeout=5))
            self.assertEqual(result["method"], "node.invoke.result")
            self.assertIs(result["params"]["ok"], ok)
            if command == "comma.vehicle_status.v1":
              self.assertEqual(json.loads(result["params"]["payloadJSON"]), {"data": {"ignition": True}})
            elif ok:
              self.assertEqual(json.loads(result["params"]["payloadJSON"]), {"source": "synthetic"})
            if not ok:
              if command == "system.run":
                params["ICOpenClawNode"] = False
            ws.send(json.dumps({"type": "res", "id": result["id"], "ok": True}))
          calls.append(expected)
        except Exception as error:
          errors.append(error)

      with serve(gateway, "127.0.0.1", 0, ssl=ctx) as server:
        worker = threading.Thread(target=server.serve_forever)
        worker.start()
        try:
          profile = {"url": f"wss://127.0.0.1:{server.socket.getsockname()[1]}", "bootstrapToken": "first"}
          with patch.dict(os.environ, {"SSL_CERT_FILE": str(cert), "no_proxy": "127.0.0.1"}), patch.object(
            node, "handle", return_value={"source": "synthetic"}
          ), patch.object(node.vehicle, "snapshot", return_value={"data": {"ignition": True}}):
            element_loopback(self, "success", dirname, profile)
            profile = json.loads((root / "pairing.json").read_bytes())
            self.assertNotIn("bootstrapToken", profile)
            node.session(params, root, profile, keys)
            from websocket import create_connection
            with closing(create_connection(profile["url"], timeout=5, sslopt={"context": ssl.create_default_context()})) as ws:
              talk = voice_session.authenticate(ws, profile | {"operatorToken": "separate-talk"}, keys, None)
              talk.start()
              self.assertFalse(json.loads(ws.recv())["ok"])
          self.assertEqual(errors, [])
          self.assertEqual(len(calls), 3)
        finally:
          server.shutdown()
          worker.join(5)

  def test_nv12_snapshot_and_freshness(self):
    from PIL import Image
    buf = SimpleNamespace(width=8, height=4, stride=12, uv_offset=48, data=bytes([128]) * 72)
    class Client:
      timestamp_eof = time.monotonic_ns()
      def __init__(self, *_):
        pass
      def connect(self, blocking):
        return not blocking
      def recv(self, timeout_ms):
        return buf
    with patch.dict(sys.modules, {"msgq.visionipc": SimpleNamespace(VisionIpcClient=Client)}):
      for width, size in [(1, (1, 1)), (640, (4, 2))]:
        frame = sensors.camera("road", {"road": 1}, width, 80)
        with Image.open(io.BytesIO(base64.b64decode(frame["base64"]))) as decoded:
          self.assertEqual(decoded.size, size)
          self.assertEqual(decoded.format, "JPEG")
      Client.timestamp_eof = time.monotonic_ns() - 3_000_000_000
      with self.assertRaises(sensors.ReadingError):
        sensors.camera("road", {"road": 1}, 640, 80)
