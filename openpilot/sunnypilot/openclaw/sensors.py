"""On-demand reads from existing GNSS and camera publishers."""
import base64
import io
import math
from functools import lru_cache
import time
from datetime import UTC, datetime


CAMERAS = {"road": "narrowRoadCameraState", "wide": "wideRoadCameraState", "cabin": "cabinCameraState"}


class ReadingError(Exception):
  def __init__(self, code: str, message: str):
    super().__init__(message)
    self.code = code


def gnss_result(fix, now_ms, oldest_ms):
  lat, lon, accuracy = fix.latitude, fix.longitude, fix.horizontalAccuracy
  age = now_ms - fix.unixTimestampMillis
  if not (fix.hasFix and fix.unixTimestampMillis >= oldest_ms and -1000 <= age <= 10000 and -90 <= lat <= 90 and -180 <= lon <= 180 and
          math.isfinite(accuracy) and accuracy > 0):
    raise ReadingError("LOCATION_UNAVAILABLE", "No current GNSS fix with a known accuracy")
  return {"lat": lat, "lon": lon, "accuracyMeters": accuracy, "source": "gnss",
          "timestamp": datetime.fromtimestamp(fix.unixTimestampMillis / 1000, UTC).isoformat()}


@lru_cache(maxsize=1)
def gps_reader():
  from openpilot.cereal import messaging
  return messaging.SubMaster(["gpsLocation", "gpsLocationExternal"])


def location(args):
  from openpilot.selfdrive.navigation.helpers import latest_gps_source

  if (set(args) - {"desiredAccuracy", "timeoutMs", "maxAgeMs"} or
      args.get("desiredAccuracy", "precise") not in ("balanced", "precise")):
    raise ReadingError("INVALID_REQUEST", "The GNSS reader provides measured accuracy and does not provide a coarse location mode")
  timeout, age = args.get("timeoutMs", 2500), args.get("maxAgeMs", 10000)
  if type(timeout) is not int or timeout <= 0 or type(age) is not int or age < 0:
    raise ReadingError("INVALID_REQUEST", "Invalid location time limits")
  oldest = time.time_ns() // 1_000_000 - min(age, 10000)
  deadline = time.monotonic() + min(timeout, 3000) / 1000
  sm = gps_reader()
  while time.monotonic() < deadline:
    sm.update(min(200, max(1, int((deadline - time.monotonic()) * 1000))))
    source = latest_gps_source(sm)
    if source:
      try:
        return gnss_result(sm[source], time.time_ns() // 1_000_000, oldest)
      except ReadingError:
        continue
  raise ReadingError("LOCATION_UNAVAILABLE", "GNSS is offline or has no fresh fix")


def camera_sources(cabin_allowed):
  from msgq.visionipc import VisionIpcClient
  from openpilot.system.camerad.snapshot import VISION_STREAMS

  available = VisionIpcClient.available_streams("camerad", False)
  return {key: VISION_STREAMS[topic] for key, topic in CAMERAS.items()
          if (key != "cabin" or cabin_allowed) and VISION_STREAMS[topic] in available}


def camera(key, streams, max_width, quality):
  from msgq.visionipc import VisionIpcClient
  from PIL import Image
  import numpy as np

  if key not in streams:
    raise ReadingError("CAMERA_UNAVAILABLE", "The requested camera is unavailable")
  client = VisionIpcClient("camerad", streams[key], True)
  if not client.connect(False):
    raise ReadingError("CAMERA_UNAVAILABLE", "Camera service is offline")
  buf = client.recv(timeout_ms=600)
  if buf is None or not 0 <= time.monotonic_ns() - client.timestamp_eof <= 2_000_000_000:
    raise ReadingError("CAMERA_UNAVAILABLE", "No current frame")
  # Downsample the bounded NV12 view before color conversion. Do not copy a full-resolution RGB frame.
  step = max(2, 2 * math.ceil(buf.width / (2 * max_width)))
  data = np.frombuffer(buf.data, dtype=np.uint8)
  y = data[:buf.height * buf.stride].reshape(buf.height, buf.stride)[:, :buf.width]
  uv = data[buf.uv_offset:buf.uv_offset + buf.height // 2 * buf.stride].reshape(buf.height // 2, buf.stride)
  planes = np.stack((y[::step, ::step], uv[::step // 2, :buf.width:step],
                     uv[::step // 2, 1:buf.width:step]), axis=-1)
  image = Image.frombytes("YCbCr", (planes.shape[1], planes.shape[0]), planes.tobytes()).convert("RGB")
  out = io.BytesIO()
  image.save(out, format="JPEG", quality=quality)
  if out.tell() > 350_000:
    raise ReadingError("CAMERA_UNAVAILABLE", "Frame exceeds snapshot limit")
  return {"format": "jpg", "width": image.width, "height": image.height,
          "base64": base64.b64encode(out.getvalue()).decode("ascii")}


def handle(command, args, params):
  if not params.get_bool("ICOpenClawNode"):
    raise ReadingError("NOT_ENABLED", "OpenClaw Node is disabled")
  if command == "location.get" and params.get_bool("ICOpenClawLocation"):
    return location(args)
  if command in ("camera.snap", "camera.list") and params.get_bool("ICOpenClawCamera"):
    if set(args) - ({"deviceId", "facing", "format", "maxWidth", "quality", "delayMs"} if command == "camera.snap" else set()):
      raise ReadingError("INVALID_REQUEST", "Unsupported camera options")
    streams = camera_sources(params.get_bool("ICOpenClawCabin") and params.get_bool("RecordFront"))
    if command == "camera.list":
      return {"devices": [{"id": k, "name": k, "facing": "front" if k == "cabin" else "back"} for k in streams]}
    facing = args.get("facing", "back")
    if facing not in ("front", "back"):
      raise ReadingError("INVALID_REQUEST", "Unknown camera facing")
    key = args.get("deviceId", "cabin" if facing == "front" else "road")
    if not isinstance(key, str) or key not in CAMERAS:
      raise ReadingError("INVALID_REQUEST", "Unknown camera ID")
    width, quality, delay = args.get("maxWidth", 640), args.get("quality", 0.75), args.get("delayMs", 0)
    if (args.get("format", "jpg") != "jpg" or type(width) is not int or width < 1 or
        type(quality) not in (int, float) or not 0 <= quality <= 1 or type(delay) is not int or not 0 <= delay <= 1000):
      raise ReadingError("INVALID_REQUEST", "Unsupported snapshot parameters")
    if delay:
      time.sleep(delay / 1000)
    return camera(key, streams, min(640, width), max(1, min(90, round(quality * 100))))
  raise ReadingError("NOT_ENABLED", "Command is unavailable or disabled on this device")
