# OpenClaw Node proof of concept

The offroad IC settings page accepts an OpenClaw setup code containing a TLS gateway address and a bootstrap token. Local device approval at the gateway may be required. The panel shows connection status and has independent switches for GNSS, road cameras and the cabin camera. The manager starts the reader while the main switch is enabled on comma hardware. Pairing keys and the post-approval device token are kept in a private directory on the device.

The reader requests published GNSS fixes and camera frames on demand. A fix includes horizontal accuracy and its UTC timestamp. Camera IDs are `road`, `wide` and `cabin`. Cabin frames also require the native cabin recording preference. A stopped publisher yields an unavailable result. The reader does not bring up camera or GNSS services itself. Snapshot encoding requires Pillow in the device Python environment. The camera commands are omitted when that dependency is absent.

The wire contract is native Gateway protocol 4 with an Ed25519 device identity. After device pairing the gateway companion in `gateway/` exposes the assigned computer through the existing device manager. `onboard_status` reads a GNSS fix or lists available cameras. `onboard_snapshot` returns one JPEG to the requesting turn. Each operation takes a managed device ID. Local device switches and the cabin recording preference apply at capture and again when the result is released.

### Vehicle reads

The existing `onboard_status` tool accepts a managed `device` and one `action`. Each additional action is off by default. Enable it in the offroad IC settings, allow the corresponding `comma.<action>.v1` command for the paired node and gateway binding, and grant the intended agent `read`. For example, `{"device":"onboard","action":"vehicle_status"}` uses `comma.vehicle_status.v1`. No raw bus, file or parameter queries are supported.

- `vehicle_status`: ignition, onroad state, speed, gear, doors and other basic vehicle signals. Ignition and onroad are independent.
- `driving_status`: assistance state, MADS, cruise and lateral/longitudinal requests, not confirmation of actuator response.
- `driver_monitoring`: monitoring policy, warning level and available awareness estimates. No identity or images. A negative distraction flag does not establish attention.
- `vehicle_energy`, `driving_context`, `vehicle_diagnostics`: power and supported battery values, limits and following context, or device and vehicle health.
- `vehicle_surroundings`: generic tracks, leads and available blind-spot indications. Missing tracks never imply a clear lane.

Live reads report source ages in milliseconds and unavailable topics. Missing, invalid, stale or null values are unknown. Two separately enabled local observations use bounded RAM only, and still require an explicit read:

- `vehicle_parked` additionally requires vehicle status. Only a historical pre-offroad sample of gear, standstill, parking brake and door status is available, for up to 24 hours. It is not a live check of a parked vehicle.
- `vehicle_events` returns up to 16 published AEB/FCW warning onsets from the past minute. An already active warning is marked. These are not crash detections; the node sends no unsolicited notifications.

### Gateway configuration

Install the companion next to the existing device-management package. Register the installed companion's absolute directory as `plugins.entries.device-management.config.providers["comma-sensors"]`. In the manager's device list assign the inventory ID, a name, site and room, kind `computer`, provider `comma-sensors`, and the intended agent's grants. For example, `"grants": {"example-agent":["read","observe"]}` permits status and snapshots. Grant just `read` for location and camera availability.

In `plugins.entries.comma-sensors.config.devices` configure the same inventory ID, the authenticated paired `nodeId`, the private requester's `profileId`, and the desired `commands` subset of `location.get`, `camera.list`, and `comma.camera.snapshot.v1`. The plugin scopes the device to this profile across channels. Enable the corresponding optional tools for the agent. For snapshots authorize the dedicated `comma.camera.snapshot.v1` in the gateway node command policy and on the paired node. The gateway policy checks the paired device family and a live, single-use invocation from the authorized tool. Other nodes do not need a global `camera.snap` grant for this integration.

For the gateway tests run `node --test index.test.mjs` from the companion directory with its device-management peer installed. The fixture uses the real device registry and synthetic private profiles and sensor results.

Run the isolated tests from the project root on Linux with Python 3.12, cryptography, websocket-client, websockets, Pillow, numpy and openssl available.

```sh
python -B -m unittest discover -v -s openpilot/sunnypilot/openclaw
```

The TLS test uses a loopback gateway fixture, a temporary CA certificate and synthetic sensor data. Hardware acceptance requires checking the actual UI, gateway approval, token reconnect, advertised catalog, time to acquire a fresh GNSS fix, image orientation and resource use while parked. No link to the vehicle bus or motion controls is part of this component.
