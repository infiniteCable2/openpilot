import hashlib
import http.client
import json
import ssl
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch
from urllib.parse import urlsplit

from cryptography import x509
from cryptography.hazmat.primitives import serialization

from openpilot.sunnypilot.openclaw import local_setup, node, pairing
from openpilot.sunnypilot.openclaw.enrollment import Enrollment, comparison
from openpilot.sunnypilot.openclaw.test_node import Parameters, setup_code

TOKEN = "ab" * 32
CLIENT = "22" * 32
COMMIT = "9f72ea0cf49536e3c66c787f705186df9a4378083753ae9536d65b3ad7fcddc4"
DEVICE = "630dcd2966c4336691125448bbb25b4ff412a49c732db2c8abc1b8581bd710dd"


def grant(device):
  return {"deviceId": device, "setupCode": setup_code(), "expiresAtMs": time.time_ns() // 1_000_000 + 30000}


def start():
  attempt = Enrollment(bytes(range(32)), "11" * 32, time.monotonic() + 180)
  attempt.session, attempt.server = "00" * 16, "33" * 32
  reply = attempt.receive("/pair/start", TOKEN, {"commit": COMMIT})
  return attempt, {"session": reply["session"]}, reply


class EnrollmentTests(unittest.TestCase):
  def test_element_vector(self):
    attempt, session, reply = start()
    self.assertEqual(reply["deviceId"], DEVICE)
    self.assertEqual(reply["publicKey"], "AAECAwQFBgcICQoLDA0ODxAREhMUFRYXGBkaGxwdHh8")
    self.assertTrue(0 < reply["remainingMs"] <= 180000)
    attempt.confirm()  # No advance approval
    result = attempt.receive("/pair/reveal", TOKEN, session | {"nonce": CLIENT})
    self.assertEqual(result, session | {"state": "pending"})
    self.assertEqual(attempt.code, "17990057")
    self.assertEqual(attempt.receive("/pair/status", TOKEN, session), result)
    attempt.confirm()
    self.assertEqual(attempt.receive("/pair/status", TOKEN, session), session | {"state": "confirmed"})
    self.assertEqual(attempt.receive("/pair/finish", TOKEN, session | grant(DEVICE)), session | {"state": "accepted"})
    self.assertFalse(attempt.code or attempt.bearer)
    with self.assertRaises(ValueError):
      attempt.receive("/pair/finish", TOKEN, session | grant(DEVICE))

  def test_attempt_is_consumed_on_error(self):
    for case in ("expiry", "start", "nonce", "session", "bearer", "reveal", "fields", "approval", "status",
                 "expired", "target", "operator", "missing", "cancel"):
      with self.subTest(case=case):
        a, session, _ = start()
        reveal = session | {"nonce": CLIENT}
        with self.assertRaises(ValueError):
          if case == "expiry":
            a.deadline = time.monotonic() - 1
          if case == "start":
            a.receive("/pair/start", TOKEN, {"commit": COMMIT})
          if case == "cancel":
            self.assertEqual(a.receive("/pair/cancel", TOKEN, session), session | {"state": "cancelled"})
          if case == "nonce":
            reveal["nonce"] = "33" * 32
          if case == "session":
            reveal["session"] = "01" * 16
          if case == "fields":
            reveal["extra"] = True
          a.receive("/pair/reveal", "cd" * 32 if case == "bearer" else TOKEN, reveal)
          if case == "reveal":
            a.receive("/pair/reveal", TOKEN, reveal)
          if case != "approval":
            a.confirm()
          if case != "status":
            a.receive("/pair/status", TOKEN, session)
          ticket = grant(DEVICE)
          if case == "expired":
            ticket["expiresAtMs"] = 1
          if case == "target":
            ticket["deviceId"] = "ee" * 32
          if case == "operator":
            ticket["setupCode"] = setup_code(operatorToken="forbidden")
          if case == "missing":
            del ticket["setupCode"]
          a.receive("/pair/finish", TOKEN, session | ticket)
        self.assertEqual(a.state, "failed")
        self.assertFalse(a.profile or a.code or a.bearer)
        with self.assertRaises(ValueError):
          a.receive("/pair/start", TOKEN, {"commit": COMMIT})

  def test_https_aborted(self):
    for case in ("cancel", "onroad", "invalid", "second_phone", "early_approval"):
      with self.subTest(case=case), tempfile.TemporaryDirectory() as tmp:
        element_loopback(self, case, tmp, {})

  def test_invalidated_during_gateway_reply_or_profile_write(self):
    for reason in ("cancel", "onroad", "network", "timeout"):
      for phase in ("reply", "write"):
        with self.subTest(reason=reason, phase=phase), tempfile.TemporaryDirectory() as tmp:
          self._assert_invalidated(Path(tmp), reason, phase)

  def _assert_invalidated(self, root, reason, phase):
    pairing.identity(root)
    pairing.save_profile(root, {"deviceToken": "previous"})

    def inventory():
      return {p.name: hashlib.sha256(p.read_bytes()).digest() for p in root.iterdir()}

    previous = inventory()
    setup = local_setup.Setup(Parameters(), lambda: True)
    ticket = (pairing.decode_setup(setup_code()), time.time_ns() // 1_000_000 + 30000)
    with (
      patch.object(local_setup, "wifi_ip", return_value="127.0.0.1") as wifi,
      patch.object(local_setup, "private_directory", return_value=root),
      patch.object(setup, "listen", return_value=ticket),
      patch("websocket.create_connection") as connect,
      patch.object(node, "handshake") as handshake,
      patch.object(pairing.os, "fsync") as sync,
    ):
      def invalidate(*_):
        if reason == "cancel":
          setup.cancel()
        elif reason == "onroad":
          setup.offroad = lambda: False
        elif reason == "network":
          wifi.return_value = "127.0.0.2"
        else:
          setup.deadline = 0
        return {}, {}, "replacement"

      if phase == "reply":
        handshake.side_effect = invalidate
      else:
        handshake.return_value = {}, {}, "replacement"
        sync.side_effect = invalidate
      setup.run()
      connect.assert_called_once()
      handshake.assert_called_once()
      self.assertEqual(sync.called, phase == "write")
      self.assertEqual(inventory(), previous)
      self.assertNotEqual(setup.display[0], "paired")


def element_loopback(test: unittest.TestCase, case, tmp, gateway: dict):
  params = Parameters(ICOpenClawCamera=True, ICOpenClawVehicle=True)
  offroad = True
  setup = local_setup.Setup(params, lambda: offroad)
  certificates = []
  sign = x509.CertificateBuilder.sign

  def capture(builder, *args, **kwargs):
    cert = sign(builder, *args, **kwargs)
    certificates.append(cert.public_bytes(serialization.Encoding.DER))
    return cert

  def wait_for(state):
    until = time.monotonic() + 3
    while setup.display[0] != state and time.monotonic() < until:
      time.sleep(0.01)
    test.assertEqual(setup.display[0], state)

  with (
    patch.object(local_setup, "wifi_ip", return_value="127.0.0.1"),
    patch.object(local_setup, "Discovery", autospec=True) as discovery,
    patch.object(local_setup, "private_directory", return_value=Path(tmp)),
    patch.object(x509.CertificateBuilder, "sign", new=capture),
    patch.object(node, "enroll", wraps=node.enroll) as enroll,
  ):
    worker = threading.Thread(target=setup.run, daemon=True)
    worker.start()
    try:
      wait_for("waiting")
      uri = urlsplit(setup.qr)
      _, address, sid, pin = uri.path.split("/")
      test.assertEqual((uri.scheme, uri.netloc, address), ("openclaw", "pair", setup.address))
      test.assertEqual(pin, hashlib.sha256(certificates[0]).hexdigest())
      context = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
      context.load_verify_locations(cadata=certificates[0])

      def post(path, body, status=200, token=TOKEN):
        conn = http.client.HTTPSConnection(address, context=context, timeout=3)
        try:
          conn.request("POST", "/pair/" + path, json.dumps(body) if isinstance(body, dict) else body,
                       {"Authorization": f"Bearer {token}", "Content-Type": "application/json; charset=utf-8"})
          response = conn.getresponse()
          test.assertEqual(response.status, status)
          test.assertEqual(response.getheader("Cache-Control"), "no-store")
          return json.loads(response.read())
        finally:
          conn.close()

      if case == "invalid":
        test.assertEqual(post("start", '{"commit":"x","commit":"' + COMMIT + '"}', 400), {})
        wait_for("failed")
        return
      result = post("start", {"commit": COMMIT})
      discovery.return_value.poll.assert_called_with(int(address.split(":")[1]))
      discovery.return_value.close.assert_called_once()
      test.assertEqual(sid, result["session"])
      if case == "second_phone":
        test.assertEqual(post("start", {"commit": COMMIT}, 400, token="cd" * 32), {})
        wait_for("failed")
        return
      session = {"session": sid}
      if case == "early_approval":
        setup.approve.set()
      test.assertEqual(post("reveal", session | {"nonce": CLIENT}), session | {"state": "pending"})
      if case == "early_approval":
        test.assertEqual(post("status", session), session | {"state": "pending"})
        test.assertEqual(post("cancel", session), session | {"state": "cancelled"})
        wait_for("cancelled")
        return
      wait_for("pending")
      test.assertEqual(setup.display[1], comparison(sid, pin, result["deviceId"], CLIENT, result["nonce"]))
      if case == "onroad":
        offroad = False
        wait_for("cancelled")
      elif case == "cancel":
        test.assertEqual(post("cancel", session), session | {"state": "cancelled"})
        wait_for("cancelled")
      else:
        setup.approve.set()
        wait_for("approved")
        test.assertEqual(post("status", session), session | {"state": "confirmed"})
        ticket = grant(result["deviceId"]) | {"setupCode": setup_code(**gateway)}
        test.assertEqual(post("finish", session | ticket), session | {"state": "accepted"})
        wait_for("paired")
        enroll.assert_called_once()
        _, profile, keys, commands, _ = enroll.call_args.args
        test.assertEqual(hashlib.sha256(keys[1]).hexdigest(), result["deviceId"])
        test.assertEqual(profile, gateway)
        test.assertNotIn(node.MANAGED_SNAPSHOT, commands)
        test.assertIn("comma.vehicle_status.v1", commands)
    finally:
      setup.cancel()
      worker.join(3)
      test.assertFalse(worker.is_alive())
      test.assertFalse(setup.qr or setup.address)
      test.assertEqual((Path(tmp) / "pairing.json").exists(), case == "success")
      if case != "success":
        enroll.assert_not_called()
