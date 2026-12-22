import base64
import fcntl
import hashlib
import json
import os
import re
import tempfile
from contextlib import contextmanager
from pathlib import Path
from urllib.parse import urlsplit


def unique_fields(pairs):
  obj = dict(pairs)
  if len(obj) != len(pairs):
    raise ValueError("Duplicate field")
  return obj


def decode_setup(code):
  if not isinstance(code, str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,8192}", code):
    raise ValueError("Invalid setup code")
  raw = base64.urlsafe_b64decode(code + "=" * (-len(code) % 4))
  if base64.urlsafe_b64encode(raw).decode().rstrip("=") != code:
    raise ValueError("Noncanonical setup code")
  value = json.loads(raw.decode("utf-8"), object_pairs_hook=unique_fields)
  if not isinstance(value, dict) or set(value) != {"url", "bootstrapToken"}:
    raise ValueError("Unexpected setup fields")
  if not isinstance(value["url"], str) or re.search(r"[\\\s\x00-\x1f\x7f?#]", value["url"]):
    raise ValueError("Invalid gateway address")
  url = urlsplit(value["url"])
  if url.scheme != "wss" or not url.hostname or url.username is not None or url.password is not None or url.query or url.fragment:
    raise ValueError("Pairing requires a TLS gateway address")
  if url.port == 0:
    raise ValueError("Invalid port")
  token = value.get("bootstrapToken")
  if not isinstance(token, str) or not token or len(token) > 2048:
    raise ValueError("Missing bootstrap token")
  if not re.fullmatch(r"[^\s|\x00-\x1f\x7f]+", token):
    raise ValueError("Invalid bootstrap credential")
  return value


def private_directory():
  from openpilot.common.hardware.hw import Paths
  path = Path(Paths.persist_root()) / "openclaw-node"
  path.mkdir(mode=0o700, exist_ok=True)
  if path.is_symlink() or path.stat().st_mode & 0o077:
    raise PermissionError("Node directory must be private")
  return path


@contextmanager
def locked(directory):
  with (directory / "pairing.lock").open("a") as lock:
    fcntl.flock(lock, fcntl.LOCK_EX)
    yield


def write_private(path, data, *, valid=None):
  fd, name = tempfile.mkstemp(dir=path.parent)
  try:
    with os.fdopen(fd, "wb") as out:
      out.write(data)
      out.flush()
      os.fsync(out.fileno())
    # Waiting for the file lock or flush can outlive the physical setup window.
    if valid is not None and not valid():
      raise ValueError("Setup expired")
    os.replace(name, path)
    directory = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
      os.fsync(directory)
    finally:
      os.close(directory)
  finally:
    Path(name).unlink(missing_ok=True)


def save_profile(directory, profile, expected=None, *, valid=None):
  if "bootstrapToken" in profile or "operatorToken" in profile or not profile.get("deviceToken"):
    raise ValueError("Only a durable node credential can be persisted")
  path = directory / "pairing.json"
  with locked(directory):
    if expected is not None and (not path.exists() or json.loads(path.read_bytes()) != expected):
      raise ValueError("Pairing changed")
    write_private(path, json.dumps(profile).encode(), valid=valid)


def identity(directory):
  from cryptography.hazmat.primitives import serialization
  from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey
  path = directory / "device.key"
  with locked(directory):
    if not path.exists():
      write_private(path, os.urandom(32))
    key = Ed25519PrivateKey.from_private_bytes(path.read_bytes())
  public = key.public_key().public_bytes(serialization.Encoding.Raw, serialization.PublicFormat.Raw)
  return key, public


TALK_SCOPES = ("operator.read", "operator.talk")


def connect_params(profile, nonce, now, keys, commands, *, operator=False):
  key, public = keys
  device = hashlib.sha256(public).hexdigest()
  if operator:
    if commands or not profile.get("operatorToken") or profile["operatorToken"] == profile.get("deviceToken"):
      raise ValueError("Separate Talk credential required")
    auth = {"deviceToken": profile["operatorToken"]}
  else:
    auth = {field: profile[field] for field in ("bootstrapToken", "deviceToken") if field in profile}
  if len(auth) != 1 or not isinstance(nonce, str) or not nonce or len(nonce) > 4096 or "|" in nonce:
    raise ValueError("Invalid handshake")
  family = "comma-4"
  token = next(iter(auth.values()))
  role, scopes = ("operator", list(TALK_SCOPES)) if operator else ("node", [])
  if not isinstance(token, str) or not token or any(char in token for char in "|\r\n"):
    raise ValueError("Invalid credential")
  payload = "|".join(("v3", device, "node-host", "node", role, ",".join(scopes), str(now), token, nonce, "linux", family))
  def b64(data):
    return base64.urlsafe_b64encode(data).rstrip(b"=").decode()
  return {"minProtocol": 4, "maxProtocol": 4, "role": role, "scopes": scopes, "auth": auth,
          "client": {"id": "node-host", "mode": "node", "version": "0.1.0", "platform": "linux",
                     "displayName": "comma 4", "deviceFamily": family},
          **({} if operator else {"commands": commands, "caps": sorted({cmd.split(".")[0] for cmd in commands})}),
          "device": {"id": device, "publicKey": b64(public), "signedAt": now, "nonce": nonce,
                     "signature": b64(key.sign(payload.encode()))}}
