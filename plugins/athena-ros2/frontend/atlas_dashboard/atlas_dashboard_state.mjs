export function confirmationRequest(scenario, readiness) {
  if (scenario?.state !== "awaiting_confirmation" || scenario.confirmation_status !== "pending") return null;
  if (readiness?.run_id !== scenario.run_id || readiness?.scenario_id !== scenario.scenario_id || readiness?.ready !== true) return null;
  const { run_id, scenario_id, confirmation_id } = scenario;
  if (![run_id, scenario_id, confirmation_id].every((value) => typeof value === "string" && value.length > 0)) return null;
  return { run_id, scenario_id, confirmation_id };
}

export function operatorPromptBlocksConfirmation(prompt, scenario) {
  if (!prompt?.id) return false;
  if (!prompt.answer) return true;
  const promptAt = Number(prompt.created_at) * 1000;
  const scenarioAt = Date.parse(scenario?.timestamp);
  return Number.isFinite(promptAt) && promptAt > 0
    && (!Number.isFinite(scenarioAt) || scenarioAt <= promptAt);
}

export function isBatteryChangePrompt(prompt) {
  return prompt?.kind === "battery_change"
    || (Array.isArray(prompt?.choices)
      && prompt.choices.includes("Battery changed")
      && prompt.choices.includes("Cancel run"));
}

export function stepDisplayLabel(step) {
  const label = typeof step?.label === "string" ? step.label.replace(/\s+/g, " ").trim() : "";
  if (label && label.length <= 56) return label;
  const id = typeof step?.step_id === "string"
    ? step.step_id.replace(/[-_]+/g, " ").replace(/\s+/g, " ").trim()
    : "";
  const text = id || label || "Unnamed step";
  const title = text[0].toUpperCase() + text.slice(1);
  return title.length > 56 ? `${title.slice(0, 55).trimEnd()}…` : title;
}

export function eventIsError(event) {
  return event?.name === "Step failed" || event?.name === "Scenario failed";
}

export function eventDisplayMessage(event, steps = []) {
  const message = event?.message || event?.name || "Atlas event";
  if (eventIsError(event)) return message === event.name ? message : `${event.name}: ${message}`;
  if (event?.name !== "Step started" && event?.name !== "Step completed") return message;
  const step = steps.find((item) => item.label === event.message || item.step_id === event.message);
  return step ? `${event.name === "Step started" ? "Started" : "Completed"} ${stepDisplayLabel(step)}` : message;
}

export function scenarioBrief(scenario) {
  return {
    objective: typeof scenario?.objective === "string" && scenario.objective.trim()
      ? scenario.objective.trim() : "Not provided by runner.",
    steps: Array.isArray(scenario?.steps)
      ? scenario.steps.filter((step) => step
        && ((typeof step.label === "string" && step.label.trim())
          || (typeof step.step_id === "string" && step.step_id.trim())))
        .map(stepDisplayLabel)
      : [],
  };
}

export function transformToRoom(position, room) {
  if (!position || !room) return null;
  const x = Number(position.x);
  const y = Number(position.y);
  const z = Number(position.z);
  if (![x, y, z].every(Number.isFinite)) return null;

  const dx = x - Number(room.origin_x_m || 0);
  const dy = y - Number(room.origin_y_m || 0);
  const yaw = Number(room.yaw_rad || 0);
  const cosine = Math.cos(yaw);
  const sine = Math.sin(yaw);
  return {
    x: cosine * dx + sine * dy,
    y: -sine * dx + cosine * dy,
    z: z - Number(room.origin_z_m || 0),
  };
}

export function viconAxes() {
  const origin = { x: 0, y: 0, z: 0 };
  const length = 3;
  return {
    origin,
    x: { ...origin, x: origin.x + length },
    y: { ...origin, y: origin.y + length },
    z: { ...origin, z: origin.z + length },
  };
}

export function createPlanProjector(room, width = 900, height = 480) {
  const length = Math.max(0.1, Number(room?.length_m) || 34);
  const roomWidth = Math.max(0.1, Number(room?.width_m) || 15.5);
  const padding = { left: 48, right: 24, top: 22, bottom: 42 };
  const scale = Math.min(
    (width - padding.left - padding.right) / length,
    (height - padding.top - padding.bottom) / roomWidth,
  );
  const drawingWidth = length * scale;
  const drawingHeight = roomWidth * scale;
  const left = (width - drawingWidth) / 2;
  const top = (height - drawingHeight) / 2;

  return {
    width,
    height,
    scale,
    left,
    top,
    roomLeft: left,
    roomTop: top,
    roomWidth: drawingWidth,
    roomHeight: drawingHeight,
    point(position) {
      const local = transformToRoom(position, room);
      if (!local) return null;
      return {
        x: left + (local.x + length / 2) * scale,
        y: top + (roomWidth / 2 - local.y) * scale,
      };
    },
  };
}

export function projectPoints(points, projector) {
  return points
    .map((point) => projector.point(point))
    .filter(Boolean)
    .map((point) => `${point.x.toFixed(1)},${point.y.toFixed(1)}`)
    .join(" ");
}

function finiteTriple(values) {
  return Array.isArray(values) && values.length === 3 && values.every(Number.isFinite);
}

function footprint(vertices) {
  const ordered = [...vertices].sort((a, b) => a.x - b.x || a.y - b.y);
  function edge(points) {
    const result = [];
    for (const point of points) {
      while (result.length >= 2) {
        const [a, b] = result.slice(-2);
        if ((b.x - a.x) * (point.y - a.y) - (b.y - a.y) * (point.x - a.x) > 1e-9) break;
        result.pop();
      }
      result.push(point);
    }
    return result.slice(0, -1);
  }
  return [...edge(ordered), ...edge(ordered.reverse())];
}

function replayBoxVertices(position, size, rotation, takeoffYaw) {
  const [roll, pitch, yaw] = rotation.map((degrees) => degrees * Math.PI / 180);
  const [cr, cp, cy] = [roll, pitch, yaw + takeoffYaw].map(Math.cos);
  const [sr, sp, sy] = [roll, pitch, yaw + takeoffYaw].map(Math.sin);
  const face = [[-1, -1], [1, -1], [1, 1], [-1, 1]];
  return [-1, 1].flatMap((vertical) => face.map(([along, across]) => {
    const x = along * size[0] / 2;
    const y = across * size[1] / 2;
    const z = vertical * size[2] / 2;
    const rolledY = cr * y - sr * z;
    const rolledZ = sr * y + cr * z;
    const pitchedX = cp * x + sp * rolledZ;
    return {
      x: position.x + cy * pitchedX - sy * rolledY,
      y: position.y + sy * pitchedX + cy * rolledY,
      z: position.z - sp * x + cp * rolledZ,
    };
  }));
}

export function replayLayoutGeometry(layout, room) {
  if (!layout || !room || layout.frame_id !== room.frame_id || !finiteTriple(layout.takeoff_pose)) return null;
  const [x, y, degrees] = layout.takeoff_pose;
  const yaw = degrees * Math.PI / 180;
  const cosine = Math.cos(yaw);
  const sine = Math.sin(yaw);
  const takeoff = { x, y, z: Number(room.origin_z_m) || 0 };
  const headingEnd = { x: x + cosine, y: y + sine, z: takeoff.z };
  const objects = [];
  for (const row of layout.rows || []) {
    if (!finiteTriple(row.position_m)) continue;
    const [forward, right, z] = row.position_m;
    // Takeoff-relative right is clockwise from forward in Vicon's X/Y plane.
    const position = { x: x + cosine * forward + sine * right, y: y + sine * forward - cosine * right, z };
    const vertices = finiteTriple(row.size_m) && row.size_m.every((value) => value >= 0) && finiteTriple(row.rotation_deg)
      ? replayBoxVertices(position, row.size_m, row.rotation_deg, yaw) : [];
    const outline = vertices.length ? footprint(vertices) : [];
    objects.push({ name: row.name, position, vertices, outline: outline.length >= 3 ? outline : [] });
  }
  const segments = layout.planned_path?.segments;
  const path = (Array.isArray(segments) ? segments : [])
    .filter((segment) => Array.isArray(segment) && segment.length && segment.every(finiteTriple))
    .map((segment) => segment.map(([east, north, up]) => ({ x: x + east, y: y + north, z: takeoff.z + up })));
  return { takeoff, headingEnd, objects, path, pathStatus: layout.planned_path?.status };
}

export function createPerspectiveProjector(camera, target, width, height, cameraDistance) {
  const focalLength = Math.min(width * 0.68, height) * 1.28 * camera.zoom;
  const ca = Math.cos(camera.azimuth);
  const sa = Math.sin(camera.azimuth);
  const ce = Math.cos(camera.elevation);
  const se = Math.sin(camera.elevation);
  return (point) => {
    const x = point.x - target.x;
    const y = point.y - target.y;
    const z = point.z - target.z;
    const depth = cameraDistance - (ce * ca * x + ce * sa * y + se * z);
    if (depth <= 0.1) return null;
    const scale = focalLength / depth;
    return {
      x: width / 2 + camera.panX + (-sa * x + ca * y) * scale,
      y: height / 2 + camera.panY - (-se * ca * x - se * sa * y + ce * z) * scale,
    };
  };
}

export function fitReplayCamera(camera, points, width, height, cameraDistance, zoomLimits) {
  // Orbit around the replay, and fit its projected bounds so tilted obstacles stay inside the view.
  const target = Object.fromEntries(["x", "y", "z"].map((axis) => {
    const values = points.map((point) => point[axis]);
    return [axis, (Math.min(...values) + Math.max(...values)) / 2];
  }));
  const base = { ...camera, target, zoom: 1, panX: 0, panY: 0 };
  const projected = points.map(createPerspectiveProjector(base, target, width, height, cameraDistance));
  if (projected.some((point) => !point)) return camera;
  const xs = projected.map((point) => point.x);
  const ys = projected.map((point) => point.y);
  const left = Math.min(...xs);
  const right = Math.max(...xs);
  const top = Math.min(...ys);
  const bottom = Math.max(...ys);
  // Leave room for labels and keep a useful field of view when there is only a takeoff marker.
  const minimumSpan = Math.min(width * 0.68, height) * 1.28 * 3 / cameraDistance;
  const fit = Math.min(width * 0.68 / Math.max(right - left, minimumSpan),
    height * 0.64 / Math.max(bottom - top, minimumSpan));
  const zoom = Math.min(zoomLimits.max, Math.max(zoomLimits.min, fit));
  return { ...base, zoom, panX: (width - left - right) / 2 * zoom, panY: (height - top - bottom) / 2 * zoom };
}

export function trajectoryAfterReset(points, resetTimestamp) {
  if (!Array.isArray(points)) return [];
  const resetAt = Date.parse(resetTimestamp);
  if (!Number.isFinite(resetAt)) return points;
  return points.filter((point) => Date.parse(point?.timestamp) > resetAt);
}

export function fenceGeometry(payload, room) {
  if (!payload?.ok || !room || payload.frame_id !== room.frame_id) return null;
  if (telemetryAgeSeconds(payload.checked_at) === null || !Array.isArray(payload.polygon_xy_m)
    || payload.polygon_xy_m.length < 3) return null;
  const floor = Number(room.origin_z_m) || 0;
  const polygon = payload.polygon_xy_m.map((pair) => {
    if (!Array.isArray(pair) || pair.length !== 2
      || !pair.every((value) => typeof value === "number" && Number.isFinite(value))) return null;
    return { x: pair[0], y: pair[1], z: floor };
  });
  if (polygon.some((point) => !point)) return null;
  const ceiling = payload.ceiling_z_m;
  if (ceiling !== null && (typeof ceiling !== "number" || !Number.isFinite(ceiling)
    || ceiling <= floor)) return null;
  return { polygon, ceilingZ: ceiling };
}

const BATTERY_FRESH_SECONDS = 5;

function freshBatteryPercent(battery, connected, now) {
  const age = telemetryAgeSeconds(battery?.timestamp, now);
  const valid = connected && age !== null && age <= BATTERY_FRESH_SECONDS
    && typeof battery?.percent === "number" && Number.isFinite(battery.percent)
    && battery.percent >= 0 && battery.percent <= 100;
  return valid ? battery.percent : null;
}

function armMinimumPercent(battery) {
  const minimum = battery?.arm_min_percent;
  return typeof minimum === "number" && Number.isFinite(minimum) && minimum > 0 && minimum <= 100
    ? minimum : null;
}

function batteryText(percent, minimum) {
  // Round down near a limit so 34.7% never reads as the 35% minimum.
  const limit = Math.max(15, minimum ?? 0);
  return `${percent < limit ? Math.floor(percent * 10) / 10 : Math.round(percent)}%`;
}

/** Warn when fresh PX4 battery data are below the arming minimum Atlas reports. */
export function lowBatteryWarning(battery, connected, now = Date.now()) {
  const percent = freshBatteryPercent(battery, connected, now);
  const minimum = armMinimumPercent(battery);
  if (percent === null || minimum === null || percent >= minimum) return null;
  return `Battery ${batteryText(percent, minimum)} is below PX4's ${minimum}% arming minimum. `
    + "PX4 will refuse to arm. Change the battery before this flight; Atlas will ask you to.";
}

export function viewerReadouts(battery, rcLink, connected, now = Date.now()) {
  const fresh = (timestamp, maxAge) => {
    const age = telemetryAgeSeconds(timestamp, now);
    return age !== null && age <= maxAge;
  };
  const percent = freshBatteryPercent(battery, connected, now);
  const batteryPercent = percent === null ? "—" : batteryText(percent, armMinimumPercent(battery));
  const quality = connected && rcLink?.ok && fresh(rcLink.checked_at, 10)
    && Number.isInteger(rcLink.link_quality_percent)
    && rcLink.link_quality_percent >= 0 && rcLink.link_quality_percent <= 100
    ? `${rcLink.link_quality_percent}%` : null;
  return {
    battery: batteryPercent,
    rc: quality || "—",
  };
}

function validSpeed(speed, connected, now) {
  const age = telemetryAgeSeconds(speed?.timestamp, now);
  return connected && age !== null && age <= 1
    && typeof speed?.mps === "number" && Number.isFinite(speed.mps) && speed.mps >= 0;
}

export function speedReadout(speed, connected, now = Date.now()) {
  return validSpeed(speed, connected, now) ? `${speed.mps.toFixed(2)} m/s` : "—";
}

export function speedTone(speed, connected, now = Date.now()) {
  if (!validSpeed(speed, connected, now)) return "neutral";
  if (speed.mps > 2) return "red";
  return speed.mps >= 1 ? "orange" : "green";
}

export function altitudePolyline(points, room, width = 900, height = 150) {
  if (!Array.isArray(points) || points.length === 0) return "";
  const floor = Number(room?.origin_z_m) || 0;
  const roomTop = floor + (Number(room?.height_m) || 10.8);
  const maxAltitude = Math.max(
    roomTop,
    ...points.map((point) => Number(point.z) || floor),
  );
  const minAltitude = Math.min(
    floor,
    ...points.map((point) => Number(point.z) || floor),
  );
  const range = Math.max(0.1, maxAltitude - minAltitude);
  const padding = { x: 12, y: 10 };
  return points
    .map((point, index) => {
      const x = padding.x + (index / Math.max(1, points.length - 1)) * (width - padding.x * 2);
      const z = Number(point.z);
      const y = padding.y + ((maxAltitude - z) / range) * (height - padding.y * 2);
      return `${x.toFixed(1)},${y.toFixed(1)}`;
    })
    .join(" ");
}

export function formatClock(timestamp, timeZone) {
  if (!timestamp) return "—";
  const date = new Date(timestamp);
  if (Number.isNaN(date.getTime())) return "—";
  return new Intl.DateTimeFormat(undefined, {
    hour: "2-digit",
    minute: "2-digit",
    second: "2-digit",
    timeZone,
  }).format(date);
}

export function telemetryAgeSeconds(timestamp, now = Date.now()) {
  if (!timestamp) return null;
  const recordedAt = new Date(timestamp).getTime();
  if (!Number.isFinite(recordedAt)) return null;
  return Math.max(0, (now - recordedAt) / 1000);
}
