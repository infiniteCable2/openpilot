import { AsyncLocalStorage } from "node:async_hooks";
import { createHash } from "node:crypto";
import { vehicleCommands, vehicleResult } from "./vehicle.mjs";
import { assertDeviceGrant, matchesDeviceBinding, registryFromOpenClawConfig } from "@infinitecable2/openclaw-device-management/policy";

const provider = "comma-sensors";
const snapshot = "comma.camera.snapshot.v1";
const cameras = ["road", "wide", "cabin"];
const operations = {
  ...Object.fromEntries(Object.entries(vehicleCommands).map(([action, command]) => [action, {command, permission: "read"}])),
  location: { command: "comma.location.v1", permission: "read" },
  cameras: { command: "comma.camera.list.v1", permission: "read" },
  snapshot: { command: snapshot, permission: "observe" },
};

function json(value) {
  return { content: [{ type: "text", text: JSON.stringify(value) }], details: value };
}
function failure(code, message) {
  return json({ ok: false, code, message });
}

function unavailableReading(error, action) {
  const details = error?.gatewayCode === "UNAVAILABLE" ? error.details : undefined;
  if (details?.nodeCommandDispatched === false && details.code === "NOT_CONNECTED") {
    return failure("DEVICE_OFFLINE", "The onboard computer is disconnected from the gateway.");
  }
  if (details?.nodeCommandDispatched === true) {
    const code = details.nodeError?.code;
    if (code === "NOT_ENABLED") {
      return failure("NOT_ENABLED", "The requested sensor is disabled on the onboard computer.");
    }
    if (action === "location" && code === "LOCATION_UNAVAILABLE") {
      return failure(code, "The onboard computer has no fresh GNSS fix.");
    }
    if (action === "snapshot" && code === "CAMERA_UNAVAILABLE") {
      return failure(code, "The requested camera has no current image available.");
    }
  }
  return failure("READ_UNAVAILABLE", "The device did not return a usable reading.");
}

function grants(api, context, permission) {
  const config = api.runtime.config.current();
  const plugins = config.plugins;
  if (!plugins || plugins.enabled === false || [provider, "device-management"].some(id =>
    plugins.deny?.includes(id) || (plugins.allow?.length && !plugins.allow.includes(id)))) return [];
  const registry = registryFromOpenClawConfig(config);
  const entry = config.plugins.entries[provider];
  if (!entry || entry.enabled === false || !Array.isArray(entry.config?.devices)) return [];
  const devices = entry.config.devices;
  if (new Set(devices.map(x => x.id)).size !== devices.length ||
      new Set(devices.map(x => x.nodeId)).size !== devices.length) {
    throw new Error("Ambiguous onboard device configuration");
  }
  const permitted = [];
  for (const binding of devices) {
    const device = registry.get(binding.id);
    if (!device?.grants.get(context.agentId)?.has(permission) || device.placementPending ||
        !matchesDeviceBinding(context, binding)) continue;
    assertDeviceGrant(registry, context.agentId, binding.id, provider, permission);
    // Keep the original route even if a live configuration object is edited in place.
    permitted.push({ id: binding.id, nodeId: binding.nodeId, profileId: binding.profileId,
      siteId: device.siteId, commands: binding.commands });
  }
  return permitted;
}

async function readResult(action, value, media) {
  if (Object.hasOwn(vehicleCommands, action)) return json({ok: true, ...vehicleResult(action, value)});
  if (action === "location") {
    const { lat, lon, timestamp, accuracyMeters, source } = value ?? {};
    if (source !== "gnss" || !Number.isFinite(lat) || Math.abs(lat) > 90 ||
        !Number.isFinite(lon) || Math.abs(lon) > 180 || !Number.isFinite(accuracyMeters) ||
        accuracyMeters <= 0 || typeof timestamp !== "string" || !Number.isFinite(Date.parse(timestamp))) {
      throw new Error("Invalid GNSS result");
    }
    return json({ ok: true, source, lat, lon, accuracyMeters, timestamp });
  }
  if (action === "cameras") {
    if (!Array.isArray(value?.devices) || value.devices.length > cameras.length ||
        !value.devices.every(item => cameras.includes(item?.id)) ||
        new Set(value.devices.map(item => item.id)).size !== value.devices.length) {
      throw new Error("Invalid camera list");
    }
    return json({ ok: true, cameras: value.devices.map(item => item.id) });
  }
  const { base64, width, height, format } = value ?? {};
  if (format !== "jpg" || typeof base64 !== "string" || base64.length > 466668 ||
      !Number.isInteger(width) || width < 1 || width > 640 ||
      !Number.isInteger(height) || height < 1 || height > 2048) throw new Error("Invalid snapshot");
  const bytes = Buffer.from(base64, "base64");
  if (bytes.length > 350000 || bytes.length < 5 || bytes.toString("base64") !== base64 ||
      bytes[0] !== 255 || bytes[1] !== 216 || bytes[2] !== 255 ||
      bytes.at(-2) !== 255 || bytes.at(-1) !== 217) throw new Error("Invalid JPEG");
  const dimensions = await media.getImageMetadata(bytes);
  if (dimensions?.width !== width || dimensions.height !== height) throw new Error("Invalid image dimensions");
  return { content: [{ type: "image", mimeType: "image/jpeg", data: base64 }],
    details: { ok: true, width, height } };
}

export default {
  id: provider,
  name: "Onboard computer sensors",
  register(api) {
    const pending = new AsyncLocalStorage();
    api.registerNodeInvokePolicy({
      commands: Object.values(operations).map(op => op.command),
      dangerous: true,
      async handle(ctx) {
        const call = pending.getStore();
        if (!call || call.used || ctx.command !== call.command || ctx.node?.deviceFamily !== "comma-4" ||
            ctx.nodeId !== call.nodeId || ctx.idempotencyKey !== call.key || !call.isCurrent()) {
          return { ok: false, code: "NOT_AUTHORIZED", message: "A current private device grant is required." };
        }
        call.used = true;
        return ctx.invokeNode({ params: call.params, idempotencyKey: call.key, timeoutMs: 8000 });
      },
    });
    for (const [permission, name] of [["read", "onboard_status"], ["observe", "onboard_snapshot"]]) {
      api.registerTool({
        contextVersion: 2,
        create(context) {
          if (!context.agentId || !context.runId || !context.isPrivateRequesterProfile) return null;
          let bindings;
          try { bindings = grants(api, context, permission); } catch { return null; }
          const actions = Object.keys(operations).filter(action =>
            operations[action].permission === permission &&
            bindings.some(binding => binding.commands.includes(operations[action].command)));
          if (!actions.length) return null;
          const capturing = permission === "observe";
          return {
            name,
            label: capturing ? "Onboard camera" : "Onboard sensors",
            description: capturing ? "Take one current image from an assigned camera on explicit request." :
              "Read one authorized onboard status. Missing or stale data is unknown. Parked data is historical. " +
              "Assistance flags are requests, not actuator confirmation. Driver monitoring is an estimate, not proof of attention or identity. " +
              "Tracks cannot establish a clear lane. " +
              "AEB/FCW events are advisory, not proof of a crash. Never initiate contact based on these readings.",
            parameters: { type: "object", additionalProperties: false,
              required: capturing ? ["device", "camera"] : ["device", "action"],
              properties: { device: { type: "string" },
                ...(capturing ? { camera: { type: "string", enum: cameras } } :
                  { action: { type: "string", enum: actions } }) } },
            async execute(toolCallId, args, signal) {
              const action = capturing ? "snapshot" : args?.action;
              if (!toolCallId || !args || !actions.includes(action) || typeof args.device !== "string" ||
                  (capturing && !cameras.includes(args.camera)) ||
                  Object.keys(args).some(key => key !== "device" && key !== (capturing ? "camera" : "action"))) {
                return failure("INVALID_REQUEST", "Choose a device and one of its listed operations.");
              }
              const { command } = operations[action];
              const allowed = () => {
                context.assertInvocationCurrent();
                return grants(api, context, permission)
                  .find(binding => binding.id === args.device && binding.commands.includes(command));
              };
              let initial;
              try { initial = allowed(); } catch { /* closed or revoked */ }
              if (!initial) return failure("NOT_AUTHORIZED", "Device permission is unavailable.");
              const isCurrent = () => {
                if (signal?.aborted) return false;
                try {
                  const current = allowed();
                  return !!current && current.nodeId === initial.nodeId &&
                    current.profileId === initial.profileId && current.siteId === initial.siteId;
                } catch { return false; }
              };
              const params = capturing ? { deviceId: args.camera } : {};
              const key = createHash("sha256").update(JSON.stringify([context.runId, toolCallId, initial.nodeId, command, params])).digest("hex");
              try {
                if (!isCurrent()) return failure("NOT_AUTHORIZED", "Device permission is unavailable.");
                const call = { nodeId: initial.nodeId, command, params, key, isCurrent, used: false };
                const result = await pending.run(call, () => api.runtime.nodes.invoke({
                  nodeId: initial.nodeId, command, params, idempotencyKey: key,
                  sessionKey: context.sessionKey, timeoutMs: 8000, signal, assertCurrent: () => {
                    if (!isCurrent()) throw new Error("Onboard authorization expired");
                  },
                }));
                if (!isCurrent()) return failure("NOT_AUTHORIZED", "Device permission changed during the read.");
                const reading = await readResult(action, result?.payload, api.runtime.media);
                return isCurrent() ? reading : failure("NOT_AUTHORIZED", "Device permission changed during the read.");
              } catch (error) {
                if (signal?.aborted) throw error;
                if (!isCurrent()) return failure("NOT_AUTHORIZED", "Device permission changed during the read.");
                return unavailableReading(error, action);
              }
            },
          };
        },
      }, { name, optional: true });
    }
  },
};
