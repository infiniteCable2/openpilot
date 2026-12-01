import assert from "node:assert/strict";
import { test } from "node:test";
import { fileURLToPath } from "node:url";
import { registryFromOpenClawConfig } from "@infinitecable2/openclaw-device-management/policy";
import plugin from "./index.mjs";

function fixture() {
  const snapshot = "comma.camera.snapshot.v1";
  const binding = { id: "onboard", nodeId: "a".repeat(64), profileId: "example",
    commands: ["camera.list", "location.get", snapshot] };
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
      if (req.command === snapshot) {
        const response = await policy({ ...req, node: {deviceFamily: "comma-4"}, invokeNode(args) {
          assert.deepEqual(args.params, {deviceId: "road"});
          return {ok:true, payload:{format:"jpg", base64:"/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAgGBgcGBQgHBwcJCQgKDBQNDAsLDBkSEw8UHRofHh0aHBwgJC4nICIsIxwcKDcpLDAxNDQ0Hyc5PTgyPC4zNDL/2wBDAQkJCQwLDBgNDRgyIRwhMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjIyMjL/wAARCAABAAEDASIAAhEBAxEB/8QAFQABAQAAAAAAAAAAAAAAAAAAAAj/xAAUEAEAAAAAAAAAAAAAAAAAAAAA/8QAFAEBAAAAAAAAAAAAAAAAAAAAAP/EABQRAQAAAAAAAAAAAAAAAAAAAAD/2gAMAwEAAhEDEQA/AJ/AB//Z", width:1, height:1}};
        } });
        finish();
        return response;
      }
      finish();
      return { payload: req.command === "camera.list" ? {devices:[{id:"road"}]} :
        {lat:12,lon:34,source:"gnss",timestamp:"2000-01-01T00:00:00Z",accuracyMeters:6} };
    } } },
    registerNodeInvokePolicy(spec) { assert.deepEqual(spec.commands, [snapshot]); assert.equal(spec.dangerous, true); policy=spec.handle; },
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
  assert.deepEqual(device.capabilities, ["location","cameras","snapshot"]);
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
