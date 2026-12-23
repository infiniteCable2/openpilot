import assert from "node:assert/strict";
import { test } from "node:test";
import { fileURLToPath } from "node:url";
import { registryFromOpenClawConfig } from "@infinitecable2/openclaw-device-management/policy";
import plugin from "./index.mjs";
import { vehicleCommands, vehicleResult } from "./vehicle.mjs";
import { readFileSync } from "node:fs";

function fixture() {
  const snapshot = "comma.camera.snapshot.v1";
  const binding = { id: "onboard", nodeId: "a".repeat(64), profileId: "example",
    commands: ["comma.camera.list.v1", "comma.location.v1", snapshot] };
  const managed = { id: binding.id, name: "Onboard computer", siteId: "example-site", room: "Vehicle",
    kind: "computer", provider: plugin.id, grants: { example: ["read", "observe"] } };
  const config = { plugins: { entries: {
    [plugin.id]: { enabled: true, config: {devices: [binding]} },
    "device-management": { config: { providers: { [plugin.id]: fileURLToPath(new URL(".", import.meta.url)) },
      devices: [managed] } },
  } } };
  let policy;
  const factories = {};
  const actions = [];
  let finish = () => {};
  const api = {
    runtime: { config: { current: () => config }, media: {
      async getImageMetadata() { return {width:1, height:1}; },
    }, nodes: { async invoke(req) {
      actions.push(req.command);
      if (Object.values(vehicleCommands).includes(req.command)) {
        const response = await policy({ ...req, node: {deviceFamily: "comma-4"}, invokeNode(args) {
          assert.deepEqual(args.params, {});
          return {ok:true, payload:{ action:"vehicle_status", timestamp:new Date().toISOString(), onroad:true,
            ageMs:{pandaStates:10}, unavailable:{}, data:{ignition:true} }};
        }});
        finish();
        return response;
      }
      if (req.command === snapshot) {
        const response = await policy({ ...req, node: {deviceFamily: "comma-4"}, invokeNode(args) {
          assert.deepEqual(args.params, {deviceId: "road"});
          return {ok:true, payload:{format:"jpg", base64:"/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAgGBgcGBQgHBwcJCQgKDBQNDAsLDBkSEw8UHRofHh0aHBwgJC4nICIsIxwcKDcpLDAxNDQ0Hyc5PTgyPC4zNDL/2wBDAQkJCQwLDBgNDRgyIRwhMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjL/wAARCAABAAEDASIAAhEBAxEB/8QAFQABAQAAAAAAAAAAAAAAAAAAAAj/xAAUEAEAAAAAAAAAAAAAAAAAAAAA/8QAFAEBAAAAAAAAAAAAAAAAAAAAAP/EABQRAQAAAAAAAAAAAAAAAAAAAAD/2gAMAwEAAhEDEQA/AJ/AB//Z", width:1, height:1}};
        } });
        finish();
        return response;
      }
      const response = await policy({ ...req, node: {deviceFamily: "comma-4"}, invokeNode(args) {
        assert.deepEqual(args.params, {});
        return {ok:true, payload: req.command === "comma.camera.list.v1" ? {devices:[{id:"road"}]} :
          {lat:12,lon:34,source:"gnss",timestamp:"2000-01-01T00:00:00Z",accuracyMeters:6} };
      }});
      finish();
      return response;
    } } },
    registerNodeInvokePolicy(spec) {
      assert.deepEqual(new Set(spec.commands), new Set([...binding.commands, ...Object.values(vehicleCommands)]));
      assert.equal(spec.dangerous, true);
      policy=spec.handle;
    },
    registerTool(spec, {name}) { factories[name]=spec.create; },
  };
  plugin.register(api);
  return { config, binding, managed, factories, actions, policy, onResult(fn) {finish=fn;},
    context(channel) { return {agentId:"example",runId:"test",sessionKey:"example/"+channel,
      messageChannel:channel,isPrivateRequesterProfile:id=>id==="example",assertInvocationCurrent() {}}; } };
}

test("displays the managed computer and permits only its granted capabilities across ingresses", async () => {
  const f = fixture();
  const device = registryFromOpenClawConfig(f.config).get("onboard");
  assert.deepEqual(device.capabilities, ["location","cameras","snapshot", ...Object.keys(vehicleCommands)]);
  assert.deepEqual(device.tools, {status:"onboard_status", observe:"onboard_snapshot"});
  for (const channel of ["matrix", "echo", "assistant"]) {
    const context=f.context(channel);
    const status=f.factories.onboard_status(context);
    const location=await status.execute("location", {device:"onboard",action:"location"});
    assert.equal(location.details.accuracyMeters,6);
    const list=await status.execute("list", {device:"onboard",action:"cameras"});
    assert.deepEqual(list.details.cameras, ["road"]);
    const image=await f.factories.onboard_snapshot(context).execute("photo",{device:"onboard",camera:"road"});
    assert.equal(image.content[0].type,"image");
    assert.equal(image.details.ok,true);
    assert.equal(f.factories.onboard_status({...context,agentId:"other"}),null);
    assert.equal(f.factories.onboard_snapshot({...context,isPrivateRequesterProfile:()=>false}),null);
  }
  assert.equal(f.actions.length,9);
});

test("vehicle status requires an exact binding and a current private grant", async () => {
  const f = fixture();
  const context = f.context("matrix");
  const args = {device:"onboard", action:"vehicle_status"};
  assert.equal((await f.factories.onboard_status(context).execute("no", args)).details.code, "INVALID_REQUEST");
  f.binding.commands.push(vehicleCommands.vehicle_status);
  const read = f.factories.onboard_status(context);
  assert.equal((await read.execute("ok", args)).details.data.ignition, true);
  assert.equal((await read.execute("scope", {...args,action:"driving_status"})).details.code, "INVALID_REQUEST");
  assert.equal((await f.policy({command:vehicleCommands.vehicle_status})).ok, false);
  f.onResult(() => f.binding.commands.pop());
  assert.equal((await read.execute("revoked", args)).details.code, "NOT_AUTHORIZED");
});

test("vehicle schemas reject mixed scopes, fabricated events and unlabeled history", () => {
  const manifest = JSON.parse(readFileSync(new URL("./openclaw.plugin.json", import.meta.url)));
  const names = manifest.configSchema.properties.devices.items.properties.commands.items.enum;
  for (const command of Object.values(vehicleCommands)) assert.ok(names.includes(command));
  const base = {timestamp:new Date().toISOString(), onroad:false, ageMs:{}, unavailable:{}};
  for (const [action, data] of [
    ["vehicle_energy", {lat:12}], ["vehicle_parked", {doorOpen:false}],
    ["vehicle_events", {observing:true, events:[{name:"crash"}]}],
    ["vehicle_surroundings", {objects:[{source:"radar", distanceM:10, text:"untrusted"}]}],
  ]) assert.throws(() => vehicleResult(action, {...base,action,data}));
  const event = {id:"a".repeat(32), ageMs:100, name:"stockAeb", alreadyActive:false};
  const data = {events:[event],observing:true};
  assert.deepEqual(vehicleResult("vehicle_events", {...base,action:"vehicle_events", data}).data, data);
});
test("rejects raw camera invocation, stale custody, unexpected device and in-flight grant removal", async () => {
  const f=fixture();
  const context=f.context("matrix");
  const photo=f.factories.onboard_snapshot(context);
  const input={device:"onboard",camera:"road"};
  assert.equal((await f.policy({})).code,"NOT_AUTHORIZED");
  assert.equal((await photo.execute("photo",{...input,device:"other"})).details.code,"NOT_AUTHORIZED");
  context.assertInvocationCurrent=()=>{throw new Error("expired");};
  assert.equal((await photo.execute("photo",input)).details.code,"NOT_AUTHORIZED");
  assert.equal(f.actions.length,0);
  context.assertInvocationCurrent=()=>{};
  f.onResult(()=>{f.managed.grants.example=["read"];});
  const result=await photo.execute("photo",input);
  assert.equal(result.details.code,"NOT_AUTHORIZED");
  assert.equal(result.content[0].type,"text");
  assert.equal(f.factories.onboard_snapshot(context),null);
});

test("distinguishes an offline computer from local sensor failures and suppresses raw errors", async () => {
  const f = fixture();
  const context = f.context("matrix");
  const read = f.factories.onboard_status(context);
  const photo = f.factories.onboard_snapshot(context);
  for (const [action, details, expected] of [
    ["location", { nodeCommandDispatched: false, code: "NOT_CONNECTED" }, "DEVICE_OFFLINE"],
    ["location", { nodeCommandDispatched: true, nodeError: { code: "LOCATION_UNAVAILABLE" } }, "LOCATION_UNAVAILABLE"],
    ["snapshot", { nodeCommandDispatched: true, nodeError: { code: "CAMERA_UNAVAILABLE" } }, "CAMERA_UNAVAILABLE"],
    ["snapshot", { nodeCommandDispatched: true, nodeError: { code: "NOT_ENABLED" } }, "NOT_ENABLED"],
    ["location", { nodeCommandDispatched: true, nodeError: { code: "CAMERA_UNAVAILABLE" } }, "READ_UNAVAILABLE"],
    ["location", { nodeError: { code: "LOCATION_UNAVAILABLE" } }, "READ_UNAVAILABLE"],
  ]) {
    f.onResult(() => {
      throw Object.assign(new Error("synthetic private detail"), { gatewayCode: "UNAVAILABLE", details });
    });
    const result = action === "snapshot"
      ? await photo.execute("sensor-case", { device: "onboard", camera: "road" })
      : await read.execute("sensor-case", { device: "onboard", action });
    assert.equal(result.details.code, expected);
    assert.doesNotMatch(JSON.stringify(result), /synthetic private detail/);
  }
});

test("offers an independently bound dashcam as read-only status without a camera grant", async () => {
  const manifest = JSON.parse(readFileSync(new URL("./openclaw.plugin.json", import.meta.url), "utf8"));
  assert.deepEqual(manifest.setup?.personalInventoryKinds, ["dashcam"]);
  assert.equal(manifest.setup?.personalInventoryNodeIdentity, true);
  const f = fixture();
  f.managed.kind = "dashcam";
  f.managed.grants.example = ["read"];
  f.binding.commands = [vehicleCommands.vehicle_status];
  const context = f.context("matrix");
  const tool = f.factories.onboard_status(context);
  assert.deepEqual(tool.parameters.properties.action.enum, ["vehicle_status"]);
  assert.equal(f.factories.onboard_snapshot(context), null);
  const result = await tool.execute("status", {device:"onboard",action:"vehicle_status"});
  assert.equal(result.details.data.ignition, true);
  assert.deepEqual(f.actions, [vehicleCommands.vehicle_status]);
  f.managed.placementPending = true;
  assert.equal(f.factories.onboard_status(context), null);
});

for (const change of ["site", "role", "denied", "allow", "replacement"]) {
  test("discards a late dashcam status after " + change, async () => {
    const f = fixture();
    f.managed.kind = "dashcam";
    f.managed.grants.example = ["read"];
    f.binding.commands = [vehicleCommands.vehicle_status];
    const tool = f.factories.onboard_status(f.context("matrix"));
    f.onResult(() => {
      if (change === "site") f.managed.siteId = "other-site";
      if (change === "role") f.managed.grants.example = ["observe"];
      if (change === "denied") f.config.plugins.deny = [plugin.id];
      if (change === "allow") f.config.plugins.allow = [plugin.id];
      if (change === "replacement") f.binding.nodeId = "b".repeat(64);
    });
    const result = await tool.execute("read", {device:"onboard",action:"vehicle_status"});
    assert.equal(result.details.code, "NOT_AUTHORIZED");
    assert.equal(result.details.data, undefined);
    assert.deepEqual(f.actions, [vehicleCommands.vehicle_status]);
  });
}

for (const change of ["node", "site", "profile", "command", "device"]) {
  test("a prepared tool cannot read a different binding after changing the " + change, async () => {
    const f = fixture();
    f.managed.kind = "dashcam";
    f.managed.grants.example = ["read"];
    f.binding.commands = [vehicleCommands.vehicle_status];
    const context = f.context("matrix");
    // Both profiles can be valid. Consent still concerns one specific assignment.
    context.isPrivateRequesterProfile = id => ["example", "second"].includes(id);
    const input = { device: f.binding.id, action: "vehicle_status" };
    const addDevice = () => {
      const second = { ...f.binding, id: "another", nodeId: "b".repeat(64), commands: [vehicleCommands.vehicle_status] };
      f.config.plugins.entries[plugin.id].config.devices.push(second);
      f.config.plugins.entries["device-management"].config.devices.push({ ...f.managed, id: second.id });
    };
    if (change === "command") {
      addDevice();
      f.binding.commands = ["comma.camera.list.v1"];
    }
    const prepared = f.factories.onboard_status(context);
    if (change === "node") f.binding.nodeId = "c".repeat(64);
    if (change === "site") f.managed.siteId = "another-site";
    if (change === "profile") f.binding.profileId = "second";
    if (change === "command") f.binding.commands.push(vehicleCommands.vehicle_status);
    if (change === "device") {
      addDevice();
      input.device = "another";
    }
    const old = await prepared.execute("old", input);
    assert.equal(old.details.code, "NOT_AUTHORIZED");
    assert.deepEqual(f.actions, []);
    const fresh = await f.factories.onboard_status(context).execute("new", input);
    assert.equal(fresh.details.ok, true);
    assert.deepEqual(f.actions, [vehicleCommands.vehicle_status]);
  });
}

test("a room correction keeps the same target, a replacement also blocks a prepared snapshot", async () => {
  const f = fixture();
  const context = f.context("matrix");
  const photo = f.factories.onboard_snapshot(context);
  const input = { device: f.binding.id, camera: "road" };
  f.managed.room = "Garage";
  assert.equal((await photo.execute("same", input)).details.ok, true);
  f.binding.nodeId = "b".repeat(64);
  assert.equal((await photo.execute("moved", input)).details.code, "NOT_AUTHORIZED");
  assert.deepEqual(f.actions, ["comma.camera.snapshot.v1"]);
});
