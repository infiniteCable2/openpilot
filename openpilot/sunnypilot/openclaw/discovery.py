"""Short-lived IPv4 DNS-SD advertisement for the local setup listener on AGNOS."""
from contextlib import suppress
import secrets
import socket
import struct
import time

MDNS = ("224.0.0.251", 5353)
SERVICE = b"\x0e_openclaw-pair\x04_tcp\x05local\0"
TTL = 10


class Discovery:
  """Driven by the HTTPS accept loop. No threads, service manager or persistent names."""
  def __init__(self, ip):
    self.ip = socket.inet_aton(ip)
    name = b"setup-" + secrets.token_hex(8).encode("ascii")
    label = bytes([len(name)]) + name
    self.instance = label + SERVICE
    self.host = label + b"\x05local\0"
    self.port = None
    self.sock = None
    self.sent = 0
    self.next_send = 0

  def _open(self):
    sock = self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setblocking(False)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, self.ip)
    sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 255)
    sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 0)
    # Linux IP_MULTICAST_ALL defaults to listening on memberships of other sockets, too.
    sock.setsockopt(socket.IPPROTO_IP, getattr(socket, "IP_MULTICAST_ALL", 49), 0)
    sock.bind(MDNS)
    sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, socket.inet_aton(MDNS[0]) + self.ip)

  def _send(self, ttl):
    def record(owner, kind, value):
      flags = 1 if kind == 12 else 0x8001  # Shared PTR, cache-flush on unique records only.
      return owner + struct.pack("!HHIH", kind, flags, ttl, len(value)) + value

    packet = (struct.pack("!6H", 0, 0x8400, 0, 1, 0, 3)
              + record(SERVICE, 12, self.instance)
              + record(self.instance, 33, struct.pack("!HHH", 0, 0, self.port) + self.host)
              + record(self.instance, 16, b"\0")
              + record(self.host, 1, self.ip))
    self.sock.sendto(packet, MDNS)

  def _queried(self):
    # Only browse/resolve questions for this offer. Never follow pointers or reply to a sender address.
    for _ in range(8):
      try:
        packet, (_, port) = self.sock.recvfrom(512)
      except BlockingIOError:
        return False
      if port != MDNS[1] or len(packet) < 12 or packet[2] or packet[4:6] == b"\0\0":
        continue
      question = packet[12:].lower()
      for owner, kinds in ((SERVICE, (12, 255)), (self.instance, (16, 33, 255)), (self.host, (1, 255))):
        if question.startswith(owner) and len(question) >= len(owner) + 4:
          kind, qclass = struct.unpack_from("!HH", question, len(owner))
          if kind in kinds and qclass & 0x7fff == 1:
            return True
    return False

  def poll(self, port):
    try:
      if self.port is None:
        self.port = port
        self._open()
      now = time.monotonic()
      if self.sock and now >= self.next_send and (self.sent < 2 or self._queried()):
        self._send(TTL)
        self.sent += 1
        self.next_send = now + 1
    except OSError:
      # Wi-Fi policy or an existing responder may prevent discovery. QR and manual pairing remain available.
      self.close()

  def close(self):
    if self.sock:
      if self.sent:
        with suppress(OSError):
          self._send(0)
      with suppress(OSError):
        self.sock.close()
      self.sock = None
