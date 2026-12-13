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

Install the companion next to a device manager supporting kind `dashcam`. Register it as provider `comma-sensors`. Create a separate inventory device for the onboard computer; use the vehicle as its location, not as the node's inventory ID. Grant `read` only for requested status actions and `observe` separately for snapshots.

In `plugins.entries.comma-sensors.config.devices` bind the same inventory ID, authenticated `nodeId`, private requester's `profileId` and an explicit `commands` subset from `device-provider.json`. All actions use the gateway's single-use invocation policy. Deploy the companion and node together: `comma.location.v1`, `comma.camera.list.v1` and `comma.camera.snapshot.v1` replace generic remote commands. Do not grant the legacy names.

### Voice bench adapter (not started by the manager)

The sensor connection keeps role `node` and no operator scopes. The independent `voice_session.run_voice` bench entry point takes an explicitly provisioned profile with a **separate** operator token for the same TLS gateway and Ed25519 device. No sensor pairing, wake word, or remote RPC grants Talk access. Only `operator.read` and `operator.talk` are accepted. Gateway-wide read access requires separate approval. The Talk key is a routing hint, not authentication. Bind the authenticated paired device to the private requester on the gateway.

On MICI, assistant and local wake are independent off-by-default choices. A fresh readiness heartbeat in shared memory is required for the button. Tap to start, tap the highlighted microphone to finish input, or tap the square to stop. A local Stop decision interrupts a turn, including buffered audio and playback. The transport uses `talk.session` with PCM16 mono (16 kHz input, 24 kHz output), explicit client input completion and no media tools. The caller must supply a bounded nonblocking speaker with `enqueue(pcm) -> bool`, `idle()` and `clear()` and independent warning priority. No default audio device is opened or mixed with soundd here. Do not start it as a driving service.

The optional helper consumes 50 ms blocks from micd, retaining separate Techo5 frontend histories for Nova (20 ms) and Stop (10 ms, stride 3). Build in an **empty temporary directory** with Go 1.22+, using an existing Techo5 checkout at `4a20e3e812aeb7497439a3495ed37de46a7e0a83`. Set `ECHOD` to that checkout's echod directory, `NODE_SRC` to this openclaw directory. Preserve upstream license notices if distributing a binary.

```sh
mkdir -p internal/lib/mwwfront
cp "$ECHOD/internal/lib/mwwfront/mwwfront.go" internal/lib/mwwfront/
cp "$NODE_SRC/keywords/main.go" .
cp "$ECHOD/third_party/microwakeword/go.sum" .
go mod init github.com/HuskerMinion/techo5/echod
go mod edit -require=github.com/zserge/microwakeword@v0.0.0 -replace=github.com/zserge/microwakeword="$ECHOD/third_party/microwakeword"
go mod tidy
CGO_ENABLED=0 GOOS=linux GOARCH=arm64 go build -o comma-keywords .
```

The bench runner expects the helper under `keywords/comma-keywords` and a trusted, read-only model directory with `stop.tflite` and optionally `nova.tflite` (V110). The helper requires pinned SHA-256 values before reporting readiness. Neither binary nor model belongs in this repository.

### Tests

For the gateway tests run `node --test index.test.mjs` from the companion directory with its device-management peer installed. The fixture uses the real device registry and synthetic private profiles and sensor results.

Run the isolated tests from the project root on Linux with Python 3.12, cryptography, websocket-client, websockets, Pillow, numpy and openssl available.

```sh
python -B -m unittest discover -v -s openpilot/sunnypilot/openclaw
```

The TLS test uses a loopback gateway fixture, a temporary CA certificate and synthetic sensor data. Hardware acceptance requires checking the actual UI, gateway approval, token reconnect, advertised catalog, time to acquire a fresh GNSS fix, image orientation and resource use while parked. No link to the vehicle bus or motion controls is part of this component.
