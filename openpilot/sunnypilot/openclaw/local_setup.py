"""Short-lived, one-client HTTPS setup on the Comma Wi-Fi address only."""
from contextlib import closing
from datetime import UTC, datetime, timedelta
import fcntl
import ipaddress
import json
import re
import socket
import ssl
import struct
import tempfile
import threading
import time

from openpilot.sunnypilot.openclaw.discovery import Discovery
from openpilot.sunnypilot.openclaw.enrollment import Enrollment
from openpilot.sunnypilot.openclaw.pairing import identity, private_directory, unique_fields

PRIVATE = tuple(map(ipaddress.IPv4Network, ("10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16")))


def wifi_ip():
  with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
    info = fcntl.ioctl(sock.fileno(), 0x8915, struct.pack("256s", b"wlan0"))  # SIOCGIFADDR, no network traffic
  ip = ipaddress.IPv4Address(info[20:24])
  if not any(ip in subnet for subnet in PRIVATE):
    raise ValueError("Private Wi-Fi required")
  return str(ip)


def tls_context(address):
  from cryptography import x509
  from cryptography.hazmat.primitives import hashes, serialization
  from cryptography.hazmat.primitives.asymmetric import ec

  key = ec.generate_private_key(ec.SECP256R1())
  now = datetime.now(UTC)
  name = x509.Name([x509.NameAttribute(x509.NameOID.COMMON_NAME, "Comma setup")])
  cert = (x509.CertificateBuilder().subject_name(name).issuer_name(name).public_key(key.public_key())
          .serial_number(x509.random_serial_number()).not_valid_before(now - timedelta(seconds=30))
          .not_valid_after(now + timedelta(seconds=180))
          .add_extension(x509.SubjectAlternativeName([x509.IPAddress(ipaddress.IPv4Address(address))]), critical=False)
          .add_extension(x509.BasicConstraints(ca=False, path_length=None), critical=True)
          .sign(key, hashes.SHA256()))
  context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
  context.minimum_version = ssl.TLSVersion.TLSv1_2
  context.options |= ssl.OP_NO_TICKET
  context.set_alpn_protocols(["http/1.1"])
  # OpenSSL requires a pathname. Both keys and certificate stay off persistent storage.
  with tempfile.TemporaryFile(dir="/dev/shm") as pem:
    pem.write(key.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8, serialization.NoEncryption()))
    pem.write(cert.public_bytes(serialization.Encoding.PEM))
    pem.flush()
    context.load_cert_chain(f"/proc/self/fd/{pem.fileno()}")
  return context, cert.fingerprint(hashes.SHA256()).hex()


def read_request(conn, host, deadline):
  def receive(size):
    left = deadline - time.monotonic()
    if left <= 0:
      raise TimeoutError
    conn.settimeout(left)
    data = conn.recv(size)
    if not data:
      raise ValueError("Truncated message")
    return data

  data = bytearray()
  while b"\r\n\r\n" not in data:
    if len(data) >= 4096:
      raise ValueError("Header limit")
    data.extend(receive(4096 - len(data)))
  headers, _, body = data.partition(b"\r\n\r\n")
  first, *lines = headers.decode("ascii").split("\r\n")
  path = re.fullmatch(r"POST (/pair/[a-z]+) HTTP/1\.1", first)
  fields = {}
  for line in lines:
    key, sep, value = line.partition(":")
    key = key.lower()
    if not sep or not re.fullmatch("[a-z0-9-]+", key) or key in fields or not value.isprintable():
      raise ValueError("Invalid header")
    fields[key] = value.strip()
  if not path or fields.get("host") != host or set(fields) & {"transfer-encoding", "content-encoding", "expect", "origin", "upgrade"}:
    raise ValueError("Invalid request")
  auth = re.fullmatch("Bearer ([0-9a-f]{64})", fields.get("authorization", ""))
  if not auth or not re.fullmatch(r"application/json(; *charset=utf-8)?", fields.get("content-type", "").lower()):
    raise ValueError("Invalid headers")
  length = fields.get("content-length", "")
  if not re.fullmatch("[1-9][0-9]{0,3}", length) or not len(body) <= int(length) <= 8192:
    raise ValueError("Invalid size")
  while len(body) < int(length):
    body.extend(receive(int(length) - len(body)))
  return path.group(1), auth.group(1), json.loads(body.decode("utf8"), object_pairs_hook=unique_fields)


def respond(conn, result):
  status = "200 OK" if result else "400 Bad Request"
  body = json.dumps(result, separators=(",", ":")).encode()
  header = (f"HTTP/1.1 {status}\r\nContent-Type: application/json\r\nContent-Length: {len(body)}\r\n"
            + "Cache-Control: no-store\r\nConnection: close\r\n\r\n")
  conn.sendall(header.encode("ascii") + body)


class Setup:
  """One offroad dialog owns one worker. Only display data crosses into the UI."""
  def __init__(self, params, offroad):
    self.params = params
    self.offroad = offroad
    self.deadline = time.monotonic() + 180
    self.address = ""
    self.qr = ""
    self.display = ("preparing", "")
    self.approve = threading.Event()
    self.cancelled = threading.Event()
    self.channel = None

  def valid(self):
    return not self.cancelled.is_set() and time.monotonic() < self.deadline and self.offroad() and not self.params.get_bool("ICOpenClawNode")

  def cancel(self):
    self.cancelled.set()
    channel = self.channel
    if channel is not None:
      try:
        channel.shutdown(socket.SHUT_RDWR)
      except OSError:
        pass

  def listen(self, ip, keys):
    context, pin = tls_context(ip)
    attempt = Enrollment(keys[1], pin, self.deadline)
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server, closing(Discovery(ip)) as discovery:
      server.bind((ip, 0))
      server.listen(1)
      server.settimeout(0.25)
      port = server.getsockname()[1]
      self.address = f"{ip}:{port}"
      self.qr = f"openclaw://pair/{self.address}/{attempt.session}/{pin}"
      self.display = ("waiting", "")
      while self.valid() and wifi_ip() == ip:
        if attempt.state == "waiting":
          discovery.poll(port)
        if self.approve.is_set():
          attempt.confirm()
          self.display = (attempt.state, "")
        try:
          client, _ = server.accept()
        except TimeoutError:
          continue
        with client:
          discovery.close()
          deadline = min(self.deadline, time.monotonic() + 5)
          client.settimeout(max(0.001, deadline - time.monotonic()))
          with context.wrap_socket(client, server_side=True, do_handshake_on_connect=False) as conn:
            self.channel = conn
            conn.do_handshake()
            try:
              args = read_request(conn, self.address, deadline)
              if not self.valid() or wifi_ip() != ip:
                return None
              result = attempt.receive(*args)
            except ValueError:
              respond(conn, {})
              raise
            respond(conn, result)
            self.channel = None
        if attempt.state == "pending" and self.display[0] != "pending":
          # Only a tap made after the comparison is visible can approve it.
          self.approve.clear()
        self.display = (attempt.state, attempt.code)
        if attempt.state == "cancelled":
          return None
        if attempt.state == "accepted":
          return attempt.profile, attempt.expires
    return None

  def run(self):
    state = "failed"
    try:
      from openpilot.sunnypilot.openclaw.node import commands, enroll
      if not self.valid():
        return
      ip = wifi_ip()
      directory = private_directory()
      keys = identity(directory)
      ticket = self.listen(ip, keys)
      if ticket is None:
        state = "cancelled"
        return
      self.display = ("connecting", "")
      profile, expiry = ticket

      def valid():
        return self.valid() and time.time_ns() // 1_000_000 < expiry and wifi_ip() == ip

      enroll(directory, profile, keys, commands(self.params, enrolling=True), valid)
      state = "paired"
    except Exception:
      # No exception, URL, request or credential is forwarded to the UI or logger.
      state = "failed"
    finally:
      self.channel = None
      self.qr = self.address = ""
      self.display = (state, "")
