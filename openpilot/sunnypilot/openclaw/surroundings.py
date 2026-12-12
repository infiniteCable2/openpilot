"""Join generic radar and lead messages, never infer a free lane or an object class."""
import math


def point(obj) -> dict | None:
  if not all(math.isfinite(x) for x in (obj.dRel, obj.yRel, obj.vRel)):
    return None
  return {"distanceM": round(obj.dRel, 2), "lateralM": round(obj.yRel, 2), "relativeKph": round(obj.vRel * 3.6, 2)}


def errors(status):
  return [key for key in ("canError", "radarFault", "wrongConfig", "radarUnavailableTemporary") if getattr(status, key)]


def surroundings(messages, caps, times):
  tracks, radar, cs = (messages.get(key) for key in ("radarTracks", "radarState", "carState"))
  faults = errors(tracks.errors) if tracks is not None else []
  if radar is not None:
    faults = sorted(set(faults + errors(radar.radarErrors)))
  by_id: dict[int, dict] = {}
  objects: list[dict] = []
  state = "unavailable"
  if tracks is not None and not faults and caps.get("radar") is not False:
    for track in tracks.points:
      item = point(track)
      if item is not None and track.trackId not in by_id:
        item.update(trackId=str(track.trackId), source="radar")
        by_id[track.trackId] = item
        objects.append(item)
    state = "reported" if objects else "noneReported"

  if radar is not None:
    aligned = tracks is not None and abs(times["radarState"] - times["radarTracks"]) <= 100_000_000
    for role in ("leadOne", "leadTwo"):
      lead = getattr(radar, role)
      if not lead.present or (lead.radar and (faults or caps.get("radar") is False)):
        continue
      values = point(lead)
      if values is None:
        continue
      if lead.radar and lead.radarTrackId >= 0:
        ident = lead.radarTrackId
        if not aligned and ident in by_id:
          # Different frame: prefer the track, not a second possibly stale object.
          continue
        item = by_id.get(ident)
        if item is None:
          item = dict(values, trackId=str(ident), source="radar")
          by_id[ident] = item
          objects.append(item)
      else:
        item = {**values, "source": "radar" if lead.radar else "vision"}
        objects.append(item)
      add_lead(item, role)
      for key, value in (("speedKph", lead.vLeadK * 3.6), ("accelerationMps2", lead.aLeadK), ("modelProbability", lead.modelProb)):
        if math.isfinite(value):
          item[key] = round(value, 3)

  result = {"tracks": state, "errors": faults, "objects": objects[:64], "truncated": len(objects) > 64}
  if cs is not None:
    for side in ("leftBlindspot", "rightBlindspot"):
      value = getattr(cs, side)
      result[side] = value if value or caps.get("bsm") else None
  return result


def add_lead(item: dict, role: str):
  item.setdefault("leads", []).append(role)
