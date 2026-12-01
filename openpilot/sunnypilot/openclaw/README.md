# OpenClaw Node proof of concept

The offroad IC settings page accepts an OpenClaw setup code containing a TLS gateway address and a bootstrap token. Local device approval at the gateway may be required. The panel shows connection status and has independent switches for GNSS, road cameras and the cabin camera. The manager starts the reader while the main switch is enabled on comma hardware. Pairing keys and the post-approval device token are kept in a private directory on the device.

The reader requests published GNSS fixes and camera frames on demand. A fix includes horizontal accuracy and its UTC timestamp. Camera IDs are `road`, `wide` and `cabin`. Cabin frames also require the native cabin recording preference. A stopped publisher yields an unavailable result. The reader does not bring up camera or GNSS services itself. Snapshot encoding requires Pillow in the device Python environment. The camera commands are omitted when that dependency is absent.

The wire contract is native Gateway protocol 4 with an Ed25519 device identity. A gateway device registration and a personal device tool assignment are separate steps. Configure the latter for the individual paired device and authorized user before agent acceptance. Camera and location grants must still be checked on the device.

Run the isolated tests from the project root on Linux with Python 3.12, cryptography, websocket-client, websockets, Pillow, numpy and openssl available.

```sh
python -B -m unittest -v openpilot.sunnypilot.openclaw.test_node openpilot.sunnypilot.openclaw.test_transport
```

The TLS test uses a loopback gateway fixture, a temporary CA certificate and synthetic sensor data. Hardware acceptance requires checking the actual UI, gateway approval, token reconnect, advertised catalog, time to acquire a fresh GNSS fix, image orientation and resource use while parked. No link to the vehicle bus or motion controls is part of this component.
