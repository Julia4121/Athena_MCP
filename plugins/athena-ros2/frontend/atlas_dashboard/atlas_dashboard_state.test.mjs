import assert from "node:assert/strict";
import test from "node:test";

import {
  altitudePolyline,
  confirmationRequest,
  createPerspectiveProjector,
  createPlanProjector,
  eventDisplayMessage,
  eventIsError,
  fenceGeometry,
  fitReplayCamera,
  isBatteryChangePrompt,
  lowBatteryWarning,
  operatorPromptBlocksConfirmation,
  replayLayoutGeometry,
  scenarioBrief,
  speedReadout,
  speedTone,
  stepDisplayLabel,
  telemetryAgeSeconds,
  trajectoryAfterReset,
  transformToRoom,
  viconAxes,
  viewerReadouts,
} from "./atlas_dashboard_state.mjs";

const room = {
  length_m: 34,
  width_m: 15.5,
  height_m: 10.8,
  frame_id: "map",
  origin_x_m: 10,
  origin_y_m: -3,
  origin_z_m: 1,
  yaw_rad: Math.PI / 2,
};

test("room transform aligns global positions with the configured room origin and yaw", () => {
  const position = transformToRoom({ x: 10, y: -1, z: 4 }, room);
  assert.ok(Math.abs(position.x - 2) < 1e-9);
  assert.ok(Math.abs(position.y) < 1e-9);
  assert.equal(position.z, 3);
});

test("plan projector centers the configured room origin", () => {
  const projector = createPlanProjector(room);
  const origin = projector.point({ x: 10, y: -3, z: 1 });
  assert.equal(origin.x, projector.left + projector.roomWidth / 2);
  assert.equal(origin.y, projector.top + projector.roomHeight / 2);
});

test("replay layout anchors right offsets and heading to the saved takeoff pose", () => {
  const layout = {
    frame_id: "map", takeoff_pose: [10, -3, 90],
    planned_path: { status: "partial", segments: [[[0, 0, 0], [1, 2, 1.2]], [[-2, 4, 1.5]]] },
    rows: [
      { name: "box", position_m: [2, 1, 0.5], size_m: [2, 1, 1], rotation_deg: [0, 0, 0] },
      { name: "marker", position_m: [1, -1, 1.5], size_m: null, rotation_deg: [0, 90, 0] },
    ],
  };
  const preview = replayLayoutGeometry(layout, room);
  assert.deepEqual(preview.takeoff, { x: 10, y: -3, z: 1 });
  assert.deepEqual(preview.headingEnd, { x: 10, y: -2, z: 1 });
  assert.deepEqual(preview.objects[0].position, { x: 11, y: -1, z: 0.5 });
  const expectedOutline = [
    [10.5, -2], [11.5, -2], [11.5, 0], [10.5, 0],
  ];
  assert.equal(preview.objects[0].outline.length, expectedOutline.length);
  for (const [index, point] of preview.objects[0].outline.entries()) {
    const [x, y] = expectedOutline[index];
    assert.ok(Math.hypot(point.x - x, point.y - y) < 1e-9);
  }
  assert.deepEqual(preview.objects[1], { name: "marker", position: { x: 9, y: -2, z: 1.5 }, vertices: [], outline: [] });
  assert.deepEqual(preview.path, [[{ x: 10, y: -3, z: 1 }, { x: 11, y: -1, z: 2.2 }], [{ x: 8, y: 1, z: 2.5 }]]);
  assert.equal(preview.pathStatus, "partial");
  assert.equal(replayLayoutGeometry({ ...layout, frame_id: "different" }, room), null);
  assert.equal(replayLayoutGeometry(null, room), null);
});

test("a tilted obstacle projects its full bounding volume onto the floor plan", () => {
  const { objects: [box] } = replayLayoutGeometry({
    frame_id: "map", takeoff_pose: [0, 0, 0],
    rows: [{ name: "box", position_m: [0, 0, 3], size_m: [2, 4, 6], rotation_deg: [90, 0, 0] }],
  }, room);
  assert.equal(box.outline.length, 4);
  assert.ok(box.outline.every(({ y }) => Math.abs(Math.abs(y) - 3) < 1e-9));
  assert.ok(box.vertices.every(({ z }) => Math.abs(Math.abs(z - 3) - 2) < 1e-9));
});

test("the 3D camera centers and fits the replay on wide and narrow maps", () => {
  const camera = { azimuth: 0.76, elevation: 0.43, zoom: 1.68, panX: 50, panY: -30 };
  const points = [
    { x: 10, y: -3, z: 0 }, { x: 10, y: -2, z: 0 },
    { x: 8, y: 1, z: 1 }, { x: 12, y: 1, z: 2 }, { x: 11, y: 0, z: 0 },
  ];
  const distance = 64.6;
  for (const width of [320, 900]) {
    const height = 440;
    const framed = fitReplayCamera(camera, points, width, height, distance, { min: 0.55, max: 100 });
    assert.deepEqual(framed.target, { x: 10, y: -1, z: 1 });
    assert.equal(framed.elevation, camera.elevation);
    assert.ok(framed.zoom > camera.zoom);
    const projected = points.map(createPerspectiveProjector(framed, framed.target, width, height, distance));
    const xs = projected.map((point) => point.x);
    const ys = projected.map((point) => point.y);
    assert.ok(xs.every((x) => x >= width * 0.15 && x <= width * 0.85));
    assert.ok(ys.every((y) => y >= height * 0.17 && y <= height * 0.83));
    assert.ok(Math.abs(Math.min(...xs) + Math.max(...xs) - width) < 1e-9);
    assert.ok(Math.abs(Math.min(...ys) + Math.max(...ys) - height) < 1e-9);
  }
  assert.deepEqual(camera, { azimuth: 0.76, elevation: 0.43, zoom: 1.68, panX: 50, panY: -30 });
});

test("Vicon axes stay at frame zero when the room center is offset and rotated", () => {
  const axes = viconAxes();
  assert.deepEqual(axes.origin, { x: 0, y: 0, z: 0 });
  assert.deepEqual(axes.x, { x: 3, y: 0, z: 0 });
  assert.deepEqual(axes.y, { x: 0, y: 3, z: 0 });
  assert.deepEqual(axes.z, { x: 0, y: 0, z: 3 });
  const projector = createPlanProjector(room);
  const origin = projector.point(axes.origin);
  assert.ok(projector.point(axes.x).y > origin.y);
  assert.ok(projector.point(axes.y).x > origin.x);
});

test("trajectory reset hides old points and draws only new arrivals", () => {
  const old = [
    { x: 0, timestamp: "2026-11-17T10:00:00.000Z" },
    { x: 1, timestamp: "2026-11-17T10:00:00.500Z" },
  ];
  const resetAt = old.at(-1).timestamp;
  assert.deepEqual(trajectoryAfterReset(old, resetAt), []);
  assert.deepEqual(trajectoryAfterReset([...old, { x: 2, timestamp: "2026-11-17T10:00:00.600Z" }], resetAt), [
    { x: 2, timestamp: "2026-11-17T10:00:00.600Z" },
  ]);
});

test("altitude profile includes the room ceiling and stale telemetry age is measurable", () => {
  const points = altitudePolyline([{ x: 0, y: 0, z: 0 }, { x: 1, y: 1, z: 5 }], {
    origin_z_m: 0,
    height_m: 10.8,
  });
  assert.notEqual(points, "");
  assert.equal(telemetryAgeSeconds("2026-10-26T10:00:00.000Z", Date.parse("2026-10-26T10:00:02.000Z")), 2);
  assert.equal(telemetryAgeSeconds("bad timestamp"), null);
});

test("imported PX4 fence stays visible and rejects invalid geometry", () => {
  const payload = {
    ok: true,
    checked_at: "2026-11-17T10:00:00Z",
    frame_id: "map",
    polygon_xy_m: [[8, -4], [12, -4], [12, 0], [8, 0]],
    ceiling_z_m: 3,
  };
  const fence = fenceGeometry(payload, room);
  assert.equal(fence.polygon.length, 4);
  assert.equal(fence.ceilingZ, 3);
  assert.deepEqual(fence.polygon[0], { x: 8, y: -4, z: 1 });
  const projected = createPlanProjector(room).point(fence.polygon[0]);
  assert.ok(Number.isFinite(projected.x) && Number.isFinite(projected.y));
  assert.ok(fenceGeometry({ ...payload, checked_at: "2020-01-01T00:00:00Z" }, room));
  assert.equal(fenceGeometry({ ...payload, checked_at: "invalid" }, room), null);
  assert.equal(fenceGeometry({ ...payload, frame_id: "odom" }, room), null);
  assert.equal(fenceGeometry({ ...payload, polygon_xy_m: [[0, 0]] }, room), null);
  assert.equal(fenceGeometry({ ...payload, ceiling_z_m: Number.NaN }, room), null);
});

test("viewer metrics show fresh battery and RC link quality", () => {
  const now = Date.parse("2026-11-17T10:00:02Z");
  const battery = { percent: 0, timestamp: "2026-11-17T10:00:00Z" };
  const rcLink = { ok: true, link_quality_percent: 98, checked_at: "2026-11-17T10:00:00Z" };
  assert.deepEqual(viewerReadouts(battery, rcLink, true, now), { battery: "0%", rc: "98%" });
  assert.equal(viewerReadouts(battery, rcLink, true, now + 6000).battery, "—");
  assert.equal(viewerReadouts({ ...battery, percent: 14.99 }, rcLink, true, now).battery, "14.9%");
  assert.equal(viewerReadouts({ ...battery, percent: 15 }, rcLink, true, now).battery, "15%");
  assert.equal(viewerReadouts(battery, rcLink, true, now + 12000).rc, "—");
  assert.equal(viewerReadouts(battery, rcLink, false, now).battery, "—");
});

test("low-battery warning uses Atlas's arming minimum and only fresh readings", () => {
  const now = Date.parse("2026-11-17T10:00:02Z");
  const battery = { percent: 34.7, arm_min_percent: 35, timestamp: "2026-11-17T10:00:00Z" };
  const warning = lowBatteryWarning(battery, true, now);
  assert.match(warning, /^Battery 34\.7% is below PX4's 35% arming minimum\./);
  assert.equal(viewerReadouts(battery, null, true, now).battery, "34.7%");
  assert.equal(lowBatteryWarning({ ...battery, percent: 35 }, true, now), null);
  assert.equal(viewerReadouts({ ...battery, percent: 60.4 }, null, true, now).battery, "60%");
  assert.equal(lowBatteryWarning({ ...battery, arm_min_percent: undefined }, true, now), null);
  assert.equal(lowBatteryWarning(battery, true, now + 6000), null);
  assert.equal(lowBatteryWarning(battery, false, now), null);
});

test("speed readout shows fresh PX4 speed and hides stale or invalid data", () => {
  const now = Date.parse("2026-11-17T10:00:02Z");
  const speed = { mps: 0.345, timestamp: "2026-11-17T10:00:02Z" };
  assert.equal(speedReadout(speed, true, now), "0.34 m/s");
  assert.equal(speedReadout(speed, true, now + 1500), "—");
  assert.equal(speedReadout({ ...speed, mps: Number.NaN }, true, now), "—");
  assert.equal(speedReadout(speed, false, now), "—");
});

test("speed tone uses the unrounded value and stays neutral for stale data", () => {
  const now = Date.parse("2026-11-17T10:00:02Z");
  const speed = { timestamp: "2026-11-17T10:00:02Z" };
  assert.equal(speedTone({ ...speed, mps: 0.999 }, true, now), "green");
  assert.equal(speedTone({ ...speed, mps: 1 }, true, now), "orange");
  assert.equal(speedTone({ ...speed, mps: 2 }, true, now), "orange");
  assert.equal(speedTone({ ...speed, mps: 2.001 }, true, now), "red");
  assert.equal(speedTone({ ...speed, mps: 2.001 }, true, now + 1500), "neutral");
});

test("only the active pending scenario exposes a confirmation request", () => {
  const waiting = {
    state: "awaiting_confirmation",
    confirmation_status: "pending",
    run_id: "run-1",
    scenario_id: "hover",
    confirmation_id: "nonce-1",
  };
  const ready = { run_id: "run-1", scenario_id: "hover", ready: true };
  assert.deepEqual(confirmationRequest(waiting, ready), {
    run_id: "run-1",
    scenario_id: "hover",
    confirmation_id: "nonce-1",
  });
  assert.equal(confirmationRequest({ ...waiting, confirmation_status: "approved" }, ready), null);
  assert.equal(confirmationRequest({ ...waiting, scenario_id: "" }, ready), null);
  assert.equal(confirmationRequest({ ...waiting, state: "running" }, ready), null);
  assert.equal(confirmationRequest(waiting, { ...ready, ready: false }), null);
});

test("operator prompts hide older scenario approval until the next runner request", () => {
  const prompt = { id: "battery-1", created_at: 100, answer: null };
  const oldScenario = { timestamp: "1970-01-01T00:01:39Z" };
  const newScenario = { timestamp: "1970-01-01T00:01:41Z" };
  assert.equal(operatorPromptBlocksConfirmation(prompt, oldScenario), true);
  assert.equal(operatorPromptBlocksConfirmation({ ...prompt, answer: "Battery changed" }, oldScenario), true);
  assert.equal(operatorPromptBlocksConfirmation({ ...prompt, answer: "Battery changed" }, newScenario), false);
  assert.equal(operatorPromptBlocksConfirmation({}, oldScenario), false);
});

test("battery prompt keeps its title when an existing dashboard omits kind", () => {
  const choices = ["Battery changed", "Cancel run"];
  assert.equal(isBatteryChangePrompt({ kind: "battery_change", choices }), true);
  assert.equal(isBatteryChangePrompt({ choices }), true);
  assert.equal(isBatteryChangePrompt({ kind: "aaa", choices: ["READY", "CANCEL"] }), false);
});

test("scenario brief shows ordered actions and ignores malformed steps", () => {
  assert.deepEqual(scenarioBrief({
    objective: " Hold position. ",
    steps: [{ label: " Take off " }, null, { label: "Hold position" }, { label: " " }],
  }), {
    objective: "Hold position.",
    steps: ["Take off", "Hold position"],
  });
  assert.deepEqual(scenarioBrief({ steps: null }), {
    objective: "Not provided by runner.",
    steps: [],
  });
});

test("long planner actions use concise step IDs on the dashboard", () => {
  const step = {
    step_id: "native-takeoff-1m",
    label: "From confirmed ground, call the native PX4 takeoff helper and verify the full measured climb.",
  };
  assert.equal(stepDisplayLabel(step), "Native takeoff 1m");
  assert.deepEqual(scenarioBrief({ steps: [step] }).steps, ["Native takeoff 1m"]);
  assert.equal(eventDisplayMessage({ name: "Step started", message: step.label }, [step]), "Started Native takeoff 1m");
  assert.equal(eventDisplayMessage({ name: "Step completed", message: step.step_id }, [step]), "Completed Native takeoff 1m");
  assert.equal(eventDisplayMessage({ name: "Step failed", message: "PX4 rejected takeoff" }, [step]), "Step failed: PX4 rejected takeoff");
});

test("joystick loss is an error in the dashboard event log", () => {
  const event = { name: "Scenario failed", message: "Failsafe landing requested: Atlas joystick input is no longer selected" };
  assert.equal(eventIsError(event), true);
  assert.equal(eventDisplayMessage(event), `Scenario failed: ${event.message}`);
  assert.equal(eventIsError({ name: "Scenario completed", message: "Hover hold" }), false);
});
