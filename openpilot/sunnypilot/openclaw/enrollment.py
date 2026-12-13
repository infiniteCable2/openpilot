"""One physical, single-use enrollment. The comparison digits never enter an HTTP response."""
import base64
import hashlib
import hmac
import re
import secrets
import time

from openpilot.sunnypilot.openclaw.pairing import decode_setup


def comparison(session, pin, device, client, server):
  transcript = "|".join(("openclaw-pair", session, pin, device, client, server))
  digest = hashlib.sha256(transcript.encode("ascii")).digest()
  return f"{int.from_bytes(digest[:8], 'big') % 100_000_000:08d}"


def hex32(value):
  return isinstance(value, str) and re.fullmatch("[0-9a-f]{64}", value) is not None


class Enrollment:
  def __init__(self, public_key, pin, deadline):
    self.device = hashlib.sha256(public_key).hexdigest()
    self.public = base64.urlsafe_b64encode(public_key).decode().rstrip("=")
    self.pin = pin
    self.deadline = deadline
    self.session = secrets.token_hex(16)
    self.server = secrets.token_hex(32)
    self.state = "waiting"
    self.code = self.commit = self.bearer = ""
    self.profile = None
    self.expires = 0

  def remaining(self):
    return min(180000, int((self.deadline - time.monotonic()) * 1000))

  def confirm(self):
    if self.state == "pending" and self.remaining() > 0:
      self.state = "approved"
      self.code = ""

  def clear(self, state):
    self.state = state
    self.code = self.commit = self.bearer = self.server = ""
    self.profile = None

  def receive(self, path, bearer, body):
    try:
      return self._receive(path, bearer, body)
    except Exception:
      self.clear("failed")
      raise

  def _receive(self, path, bearer, body):
    remaining = self.remaining()
    if remaining <= 0 or not hex32(bearer) or not isinstance(body, dict):
      raise ValueError("Invalid request")
    if self.state == "waiting" and path == "/pair/start" and set(body) == {"commit"} and hex32(body["commit"]):
      self.bearer, self.commit, self.state = bearer, body["commit"], "started"
      return {"session": self.session, "nonce": self.server, "deviceId": self.device, "publicKey": self.public, "remainingMs": remaining}

    if not hmac.compare_digest(self.bearer, bearer) or body.get("session") != self.session:
      raise ValueError("Wrong session")
    fields = set(body) - {"session"}
    if path == "/pair/cancel" and not fields:
      self.clear("cancelled")
    elif path == "/pair/reveal" and self.state == "started" and fields == {"nonce"}:
      client = body["nonce"]
      if not hex32(client) or not hmac.compare_digest(self.commit, hashlib.sha256(bytes.fromhex(client)).hexdigest()):
        raise ValueError("Commitment mismatch")
      self.code = comparison(self.session, self.pin, self.device, client, self.server)
      self.state = "pending"
    elif path == "/pair/status" and not fields and self.state in ("pending", "approved"):
      # The phone must retrieve the physical approval before handing over a ticket.
      if self.state == "approved":
        self.state = "confirmed"
    elif path == "/pair/finish" and self.state == "confirmed" and fields == {"deviceId", "setupCode", "expiresAtMs"}:
      expiry = body["expiresAtMs"]
      if body["deviceId"] != self.device or type(expiry) is not int or not time.time_ns() // 1_000_000 < expiry <= 2**53 - 1:
        raise ValueError("Wrong or expired grant")
      self.clear("accepted")
      self.profile = decode_setup(body["setupCode"])
      self.expires = expiry
    else:
      raise ValueError("Unexpected transition")
    return {"session": self.session, "state": self.state}
