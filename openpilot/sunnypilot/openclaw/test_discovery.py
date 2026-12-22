import socket
import struct
import time
import unittest
from unittest.mock import patch

from openpilot.sunnypilot.openclaw import discovery, local_setup
from openpilot.sunnypilot.openclaw.test_node import Parameters

IP = "192.168.10.5"
PORT = 42421
SERVICE = b"\x0e_openclaw-pair\x04_tcp\x05local\0"


def question(name, kind):
  return struct.pack("!6H", 0, 0, 1, 0, 0, 0) + name + struct.pack("!HH", kind, 1)


class DiscoveryTests(unittest.TestCase):
  def check_offer(self, packet, ttl):
    self.assertEqual(struct.unpack_from("!6H", packet), (0, 0x8400, 0, 1, 0, 3))
    offset = 12

    def record(owner, kind, flags):
      nonlocal offset
      self.assertEqual(packet[offset:offset + len(owner)], owner)
      offset += len(owner)
      rr_type, rr_class, seconds, size = struct.unpack_from("!HHIH", packet, offset)
      self.assertEqual((rr_type, rr_class, seconds), (kind, flags, ttl))
      offset += 10 + size
      return packet[offset - size:offset]

    instance = record(SERVICE, 12, 1)
    label = instance[:-len(SERVICE)]
    self.assertEqual(instance, label + SERVICE)
    self.assertEqual(label[0], len(label) - 1)
    self.assertRegex(label[1:], b"^setup-[0-9a-f]{16}$")
    host = label + b"\x05local\0"
    self.assertEqual(record(instance, 33, 0x8001), struct.pack("!HHH", 0, 0, PORT) + host)
    self.assertEqual(record(instance, 16, 0x8001), b"\0")
    self.assertEqual(record(host, 1, 0x8001), socket.inet_aton(IP))
    self.assertEqual(offset, len(packet))

  def test_ephemeral_service_and_goodbye(self):
    with patch.object(socket, "socket") as udp:
      offer = discovery.Discovery(IP)
      self.assertNotEqual(offer.instance, discovery.Discovery(IP).instance)
      offer.poll(PORT)
      sock = udp.return_value
      sock.bind.assert_called_once_with(("224.0.0.251", 5353))
      sock.setsockopt.assert_any_call(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(IP))
      sock.setsockopt.assert_any_call(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, socket.inet_aton("224.0.0.251") + socket.inet_aton(IP))
      offer.close()
      offer.close()
      sock.close.assert_called_once()
      self.assertEqual(sock.sendto.call_count, 2)
      for call, ttl in zip(sock.sendto.call_args_list, (10, 0), strict=True):
        packet, destination = call.args
        self.assertEqual(destination, ("224.0.0.251", 5353))
        self.check_offer(packet, ttl)

  def test_late_search_only_answers_matching_queries_with_rate_limit(self):
    with patch.object(socket, "socket") as udp, patch.object(time, "monotonic", side_effect=[0, 1, 2, 3, 3.25, 4, 5]):
      offer = discovery.Discovery(IP)
      sock = udp.return_value
      source = ("192.168.10.8", 5353)
      sock.recvfrom.side_effect = [
        (b"", source), (question(SERVICE, 12), (source[0], 1024)), (question(SERVICE, 1), source),
        (question(b"\x06_other\x04_tcp\x05local\0", 12), source), BlockingIOError(),
        (question(SERVICE.upper(), 12), source), (question(offer.instance, 33), source), (question(offer.host, 1), source),
      ]
      for count in (1, 2, 2, 3, 3, 4, 5):
        offer.poll(PORT)
        self.assertEqual(sock.sendto.call_count, count)
      offer.close()

  def test_multicast_failure_does_not_interrupt_pairing(self):
    for method in ("bind", "sendto"):
      with self.subTest(method=method), patch.object(socket, "socket") as udp:
        getattr(udp.return_value, method).side_effect = OSError
        offer = discovery.Discovery(IP)
        offer.poll(PORT)
        offer.poll(PORT)
        offer.close()
        udp.assert_called_once()
        udp.return_value.close.assert_called_once()

  def test_no_discovery_outside_waiting_window(self):
    for reason in ("cancelled", "timeout", "onroad", "enabled", "address_changed", "left_wifi"):
      with (
        self.subTest(reason=reason),
        patch.object(local_setup, "Discovery") as discovery_type,
        patch.object(local_setup, "wifi_ip", return_value=IP if reason == "address_changed" else "127.0.0.1") as wifi,
      ):
        setup = local_setup.Setup(Parameters(ICOpenClawNode=reason == "enabled"), lambda: reason != "onroad")
        if reason == "cancelled":
          setup.cancel()
        elif reason == "timeout":
          setup.deadline = 0
        elif reason == "left_wifi":
          wifi.side_effect = ["127.0.0.1", IP]
        self.assertIsNone(setup.listen("127.0.0.1", (None, bytes(32))))
        offer = discovery_type.return_value
        self.assertEqual(offer.poll.call_count, int(reason == "left_wifi"))
        offer.close.assert_called_once()
