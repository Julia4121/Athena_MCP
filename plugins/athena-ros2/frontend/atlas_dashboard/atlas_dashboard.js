import {
  altitudePolyline,
  confirmationRequest,
  createPerspectiveProjector,
  createPlanProjector,
  eventDisplayMessage,
  eventIsError,
  fenceGeometry,
  fitReplayCamera,
  formatClock,
  isBatteryChangePrompt,
  lowBatteryWarning,
  operatorPromptBlocksConfirmation,
  projectPoints,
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

const DEFAULT_PORT = 8765;
const STALE_AFTER_SECONDS = 1.5;
const FENCE_RETRY_INTERVAL_MS = 30000;
const RC_PROBE_INTERVAL_MS = 5000;
const DEFAULT_MAP_ZOOM = 1.68;
const MIN_MAP_ZOOM = 0.55;
const MAX_MAP_ZOOM = 100;
const DEFAULT_MAP_CAMERA = { azimuth: 0.76, elevation: 0.43, zoom: DEFAULT_MAP_ZOOM, panX: 0, panY: 0 };
const DEFAULT_ROOM = {
  preset: "TripleA",
  length_m: 34,
  width_m: 15.5,
  height_m: 10.8,
  frame_id: "map",
  origin_x_m: 0,
  origin_y_m: 0,
  origin_z_m: 0,
  yaw_rad: 0,
};
const elements = {
  lightMode: document.querySelector("#light-mode"),
  themeColorMeta: document.querySelector('meta[name="theme-color"]'),
  connectionBadge: document.querySelector("#connection-badge"),
  connectionLabel: document.querySelector("#connection-label"),
  connectionDetails: document.querySelector("#connection-details"),
  connectForm: document.querySelector("#connect-form"),
  droneHost: document.querySelector("#drone-host"),
  dronePort: document.querySelector("#drone-port"),
  connectButton: document.querySelector("#connect-button"),
  connectMessage: document.querySelector("#connect-message"),
  scenarioCount: document.querySelector("#scenario-count"),
  scenarioName: document.querySelector("#scenario-name"),
  confirmationPanel: document.querySelector("#confirmation-panel"),
  confirmationObjective: document.querySelector("#confirmation-objective"),
  confirmationSteps: document.querySelector("#confirmation-steps"),
  confirmationMessage: document.querySelector("#confirmation-message"),
  readinessMessage: document.querySelector("#readiness-message"),
  batteryWarning: document.querySelector("#battery-warning"),
  confirmScenario: document.querySelector("#confirm-scenario"),
  cancelScenario: document.querySelector("#cancel-scenario"),
  operatorPromptPanel: document.querySelector("#operator-prompt-panel"),
  operatorPromptTitle: document.querySelector("#operator-prompt-title"),
  operatorPromptMessage: document.querySelector("#operator-prompt-message"),
  operatorPromptLayout: document.querySelector("#operator-prompt-layout"),
  operatorLayoutObjects: document.querySelector("#operator-layout-objects"),
  operatorLayoutOmitted: document.querySelector("#operator-layout-omitted"),
  operatorPromptChoices: document.querySelector("#operator-prompt-choices"),
  flightState: document.querySelector("#flight-state"),
  flightDot: document.querySelector("#flight-dot"),
  flightMode: document.querySelector("#flight-mode"),
  positionValue: document.querySelector("#position-value"),
  yawValue: document.querySelector("#yaw-value"),
  positionFrame: document.querySelector("#position-frame"),
  progressSummary: document.querySelector("#progress-summary"),
  progressTrack: document.querySelector("#progress-track"),
  progressFill: document.querySelector("#progress-fill"),
  currentStepLabel: document.querySelector("#current-step-label"),
  currentStepState: document.querySelector("#current-step-state"),
  currentStepDot: document.querySelector("#current-step-dot"),
  stepList: document.querySelector("#step-list"),
  eventCount: document.querySelector("#event-count"),
  eventList: document.querySelector("#event-list"),
  roomSize: document.querySelector("#room-size"),
  clearTrajectory: document.querySelector("#clear-trajectory"),
  batteryValue: document.querySelector("#battery-value"),
  speedValue: document.querySelector("#speed-value"),
  rcValue: document.querySelector("#rc-value"),
  mapCanvas: document.querySelector("#map-canvas"),
  mapEmpty: document.querySelector("#map-empty"),
  mapMessage: document.querySelector("#map-message"),
  map3d: document.querySelector("#map-3d"),
  map2d: document.querySelector("#map-2d"),
  planMap: document.querySelector("#plan-map"),
  roomOutline: document.querySelector("#room-outline"),
  geofenceArea: document.querySelector("#geofence-area"),
  fenceLegend: document.querySelector("#fence-legend"),
  planReplayLayout: document.querySelector("#plan-replay-layout"),
  replayObjectsLegend: document.querySelector("#replay-objects-legend"),
  replayTakeoffLegend: document.querySelector("#replay-takeoff-legend"),
  plannedPathLegend: document.querySelector("#planned-path-legend"),
  plannedPathLabel: document.querySelector("#planned-path-label"),
  trajectoryLine: document.querySelector("#trajectory-line"),
  planAxisX: document.querySelector("#plan-axis-x"),
  planAxisY: document.querySelector("#plan-axis-y"),
  planAxisXLabel: document.querySelector("#plan-axis-x-label"),
  planAxisYLabel: document.querySelector("#plan-axis-y-label"),
  droneMarker: document.querySelector("#drone-marker"),
  altitudeLine: document.querySelector("#altitude-line"),
  altitudeFloor: document.querySelector("#altitude-floor"),
  altitudeCeiling: document.querySelector("#altitude-ceiling"),
  geofenceCeiling: document.querySelector("#geofence-ceiling"),
  altitudeCurrent: document.querySelector("#altitude-current"),
  altitudeLimits: document.querySelector("#altitude-limits"),
  lastUpdated: document.querySelector("#last-updated"),
};

let eventSource = null;
let latestSnapshot = null;
let linkConnected = false;
let eventStreamOpen = false;
let lastFlightStatus = null;
let snapshotPending = false;
let aaaPromptPending = false;
let room = DEFAULT_ROOM;
let sceneBundle = null;
let staleTimer = null;
let confirmationBusy = false;
let confirmationSubmittedKey = null;
let confirmationRenderedKey = null;
let operatorPromptBlocksApproval = false;
let replayLayout = null;
let px4Fence = null;
let rcLink = null;
let fenceIssue = "";
let nextFenceProbeAt = 0;
let nextRcProbeAt = 0;
let fenceProbePending = false;
let rcProbePending = false;
let viewerGeneration = 0;
let trajectoryResetAfter = null;

function trajectoryResetStorageKey(host = elements.droneHost.value.trim(), port = elements.dronePort.value) {
  return `atlas-trajectory-reset:${host}:${port}`;
}

const savedHost = localStorage.getItem("atlas-drone-host");
const savedPort = localStorage.getItem("atlas-drone-port");
if (savedHost) elements.droneHost.value = savedHost;
if (savedPort) elements.dronePort.value = savedPort;
else elements.dronePort.value = String(DEFAULT_PORT);
trajectoryResetAfter = sessionStorage.getItem(trajectoryResetStorageKey());

function setConnection(state, label) {
  elements.connectionBadge.dataset.state = state;
  elements.connectionLabel.textContent = label;
}

function setConnectMessage(message, tone = "") {
  elements.connectMessage.textContent = message;
  if (tone) elements.connectMessage.dataset.tone = tone;
  else delete elements.connectMessage.dataset.tone;
}

function themeColor(name) {
  return getComputedStyle(document.documentElement).getPropertyValue(name).trim();
}

function applyTheme(theme) {
  document.documentElement.dataset.theme = theme;
  elements.lightMode.checked = theme === "light";
  elements.themeColorMeta.content = themeColor("--page");
  drawThreeScene();
}

function renderViewerReadouts() {
  const values = viewerReadouts(
    latestSnapshot?.battery, rcLink, linkConnected,
  );
  elements.batteryValue.textContent = values.battery;
  if (lowBatteryWarning(latestSnapshot?.battery, linkConnected)) elements.batteryValue.dataset.tone = "warn";
  else delete elements.batteryValue.dataset.tone;
  const speed = latestSnapshot?.speed;
  elements.speedValue.textContent = speedReadout(speed, linkConnected);
  elements.speedValue.dataset.tone = speedTone(speed, linkConnected);
  elements.rcValue.textContent = values.rc;
}

async function refreshViewerProbe(kind) {
  if (!linkConnected) return;
  const fence = kind === "fence";
  const now = Date.now();
  if (fence ? px4Fence || fenceProbePending || now < nextFenceProbeAt
    : rcProbePending || now < nextRcProbeAt) return;
  if (fence) {
    fenceProbePending = true;
    nextFenceProbeAt = now + FENCE_RETRY_INTERVAL_MS;
  } else {
    rcProbePending = true;
    nextRcProbeAt = now + RC_PROBE_INTERVAL_MS;
  }
  const generation = viewerGeneration;
  try {
    const response = await fetch(`/api/atlas/px4-${kind}`, { cache: "no-store" });
    const payload = await response.json().catch(() => null);
    if (!response.ok) throw new Error(payload?.reason || `PX4 ${kind} probe failed.`);
    if (generation !== viewerGeneration) return;
    if (fence) {
      px4Fence = payload?.ok ? payload : null;
      fenceIssue = payload?.ok ? "" : (payload?.reason || "PX4 geofence readback is unavailable.");
      if (latestSnapshot) renderMap(latestSnapshot);
    } else {
      rcLink = payload?.ok ? payload : null;
      renderViewerReadouts();
    }
  } catch (error) {
    if (generation !== viewerGeneration) return;
    if (fence) {
      px4Fence = null;
      fenceIssue = error?.message || "PX4 geofence readback is unavailable.";
      if (latestSnapshot) renderMap(latestSnapshot);
    } else {
      rcLink = null;
      renderViewerReadouts();
    }
  } finally {
    if (generation === viewerGeneration) {
      if (fence) fenceProbePending = false;
      else rcProbePending = false;
    }
  }
}

function apiErrorMessage(payload, fallback) {
  return typeof payload?.error === "string" ? payload.error : fallback;
}

function resetViewerProbes() {
  viewerGeneration += 1;
  px4Fence = null;
  rcLink = null;
  fenceIssue = "";
  nextFenceProbeAt = 0;
  nextRcProbeAt = 0;
  fenceProbePending = false;
  rcProbePending = false;
}

function renderFlightStatus() {
  const telemetry = latestSnapshot?.telemetry;
  const age = telemetryAgeSeconds(telemetry?.timestamp);
  const current = linkConnected && typeof telemetry?.armed === "boolean"
    && age !== null && age <= STALE_AFTER_SECONDS;
  if (!linkConnected) lastFlightStatus = null;
  if (current) lastFlightStatus = { armed: telemetry.armed, mode: telemetry.nav_state_name };

  const state = lastFlightStatus ? (lastFlightStatus.armed ? "Active" : "Disarmed") : "Unknown";
  elements.flightState.textContent = lastFlightStatus?.armed && !current ? `${state} (last reported)` : state;
  elements.flightDot.dataset.state = current ? (lastFlightStatus.armed ? "active" : "disarmed") : "unknown";
  const mode = lastFlightStatus?.mode;
  elements.flightMode.textContent = mode && mode !== "Unavailable" ? `${mode} mode` : "Mode unavailable";
}

async function connectToDrone(event) {
  event.preventDefault();
  const host = elements.droneHost.value.trim();
  const port = Number(elements.dronePort.value);
  if (!host || !Number.isInteger(port) || port < 1 || port > 65535) {
    setConnectMessage("Enter a valid bridge address and port.", "error");
    return;
  }
  trajectoryResetAfter = sessionStorage.getItem(trajectoryResetStorageKey(host, port));

  elements.connectButton.disabled = true;
  elements.connectButton.textContent = "Connecting…";
  setConnection("connecting", "Connecting");
  setConnectMessage("Checking the Atlas telemetry bridge…");
  eventSource?.close();
  eventSource = null;
  eventStreamOpen = false;
  linkConnected = false;
  resetViewerProbes();
  renderFlightStatus();
  renderViewerReadouts();
  if (latestSnapshot) renderMap(latestSnapshot);

  try {
    const response = await fetch("/api/atlas/connect", {
      method: "POST",
      headers: { "Content-Type": "application/json", Accept: "application/json" },
      body: JSON.stringify({ host, port }),
    });
    const payload = await response.json().catch(() => null);
    if (!response.ok) {
      throw new Error(apiErrorMessage(payload, `Connection request failed (${response.status}).`));
    }

    localStorage.setItem("atlas-drone-host", host);
    localStorage.setItem("atlas-drone-port", String(port));
    linkConnected = payload?.connected === true;
    if (linkConnected) {
      setConnectMessage(`Connected to ${host}:${port}. Waiting for live telemetry.`, "success");
    } else {
      elements.connectionDetails.open = true;
      setConnectMessage(
        apiErrorMessage(payload, "The bridge is not reachable yet; the dashboard will retry."),
        "error",
      );
    }
    startSnapshotStream();
  } catch (error) {
    linkConnected = false;
    elements.connectionDetails.open = true;
    renderConnectionState();
    setConnectMessage(error?.message || "Unable to connect to the Atlas bridge.", "error");
  } finally {
    elements.connectButton.disabled = false;
    elements.connectButton.textContent = "Connect";
  }
}

async function followDashboardBridge(useSavedAddress = false) {
  if (eventSource || snapshotPending || elements.connectButton.disabled) return;
  snapshotPending = true;
  const generation = viewerGeneration;
  try {
    const response = await fetch("/api/atlas/snapshot", { cache: "no-store", headers: { Accept: "application/json" } });
    if (response.status === 409 && useSavedAddress && savedHost && generation === viewerGeneration) {
      elements.connectForm.requestSubmit();
      return;
    }
    if (!response.ok) return;
    const payload = await response.json();
    if (payload?.schema_version !== 1 || generation !== viewerGeneration) return;
    linkConnected = true;
    applySnapshot(payload);
    setConnectMessage("Atlas telemetry bridge connected.", "success");
    startSnapshotStream();
    renderConnectionState();
  } catch {
    // Preparation can start the bridge after the tab is already open.
  } finally {
    snapshotPending = false;
  }
}

function startSnapshotStream() {
  eventSource?.close();
  const stream = new EventSource("/api/atlas/stream");
  eventSource = stream;
  stream.addEventListener("snapshot", (event) => {
    if (eventSource !== stream) return;
    try {
      const snapshot = JSON.parse(event.data);
      if (snapshot?.schema_version !== 1) return;
      linkConnected = true;
      eventStreamOpen = true;
      applySnapshot(snapshot);
    } catch {
      setConnectMessage("Received an unreadable telemetry update.", "error");
    }
  });
  stream.onerror = () => {
    if (eventSource !== stream) return;
    stream.close();
    eventSource = null;
    linkConnected = false;
    eventStreamOpen = false;
    resetViewerProbes();
    setConnectMessage("Waiting for the Atlas telemetry bridge.");
    renderConnectionState();
  };
}

function renderConnectionState() {
  renderFlightStatus();
  if (!linkConnected) {
    if (aaaPromptPending) setConnection("connecting", "Waiting for telemetry bridge");
    else setConnection("disconnected", "Telemetry disconnected");
    renderViewerReadouts();
    renderConfirmation(latestSnapshot?.scenario);
    return;
  }
  const age = telemetryAgeSeconds(latestSnapshot?.telemetry?.timestamp);
  if (eventStreamOpen && age === null) {
    setConnection("connected", "Bridge connected");
  } else if (age !== null && age > STALE_AFTER_SECONDS) {
    setConnection("connecting", "Telemetry stale");
  } else if (eventStreamOpen) {
    setConnection("connected", "Connected");
  } else {
    setConnection("connecting", "Connecting");
  }
  renderConfirmation(latestSnapshot?.scenario);
  renderViewerReadouts();
}

function confirmationKey(request) {
  return `${request.run_id}:${request.scenario_id}:${request.confirmation_id}`;
}

function renderConfirmationSteps(steps) {
  const items = steps.length ? steps : ["Steps not provided by runner."];
  elements.confirmationSteps.replaceChildren(...items.map((step) => {
    const item = document.createElement("li");
    item.textContent = step;
    return item;
  }));
}

function renderConfirmation(scenario) {
  const waiting = !operatorPromptBlocksApproval
    && (scenario?.state === "awaiting_confirmation" || scenario?.state === "arming");
  elements.confirmationPanel.hidden = !waiting;
  if (!waiting) {
    elements.confirmScenario.disabled = true;
    confirmationSubmittedKey = null;
    confirmationRenderedKey = null;
    elements.confirmationMessage.textContent = "";
    delete elements.confirmationMessage.dataset.tone;
    elements.batteryWarning.textContent = "";
    return;
  }
  elements.batteryWarning.textContent = lowBatteryWarning(latestSnapshot?.battery, linkConnected) || "";
  const brief = scenarioBrief(scenario);
  elements.confirmationObjective.textContent = brief.objective;
  renderConfirmationSteps(brief.steps);
  const readiness = latestSnapshot?.readiness;
  const readinessFresh = readiness?.timestamp && Date.now() - Date.parse(readiness.timestamp) <= 1000;
  const request = confirmationRequest(scenario, readinessFresh ? readiness : null);
  const reasons = readiness?.run_id === scenario.run_id && readiness?.scenario_id === scenario.scenario_id
    ? readiness.reasons || [] : ["Waiting for live Vicon and PX4 preflight data."];
  elements.readinessMessage.textContent = scenario.state === "arming"
    ? ""
    : scenario.confirmation_status === "approved"
      ? ""
      : readinessFresh && readiness?.ready === true && reasons.length === 0
        ? "Ready · pull SH when prompted."
        : `Waiting: ${readinessFresh ? reasons.join(" ") : "Live preflight data are stale."}`;
  const currentKey = `${scenario.run_id}:${scenario.scenario_id}:${scenario.confirmation_id}`;
  if (confirmationRenderedKey !== currentKey) {
    confirmationRenderedKey = currentKey;
    confirmationSubmittedKey = null;
    delete elements.confirmationMessage.dataset.tone;
  }
  const submitted = request && confirmationSubmittedKey === confirmationKey(request);
  elements.confirmScenario.hidden = !request;
  elements.confirmScenario.disabled = !linkConnected || confirmationBusy || submitted;
  elements.cancelScenario.hidden = scenario.state !== "awaiting_confirmation" || scenario.confirmation_status !== "pending";
  if (scenario.state === "arming") {
    const remaining = Math.max(0, 10 - (Date.now() - Date.parse(scenario.timestamp)) / 1000);
    elements.confirmationMessage.textContent = `Pull SH now · ${remaining.toFixed(1)} s left.`;
    elements.confirmationMessage.dataset.tone = "success";
  } else if (scenario.confirmation_status === "approved") {
    elements.confirmationMessage.textContent = "Confirmed · checking PX4. Wait for “Pull SH now”.";
    elements.confirmationMessage.dataset.tone = "success";
  } else if (submitted) {
    elements.confirmationMessage.textContent = "Approval sent.";
    elements.confirmationMessage.dataset.tone = "success";
  } else if (!elements.confirmationMessage.dataset.tone || elements.confirmationMessage.dataset.tone !== "error") {
    elements.confirmationMessage.textContent = "";
    delete elements.confirmationMessage.dataset.tone;
  }
}

async function confirmScenario() {
  if (operatorPromptBlocksApproval) return;
  const readiness = latestSnapshot?.readiness;
  const fresh = readiness?.timestamp && Date.now() - Date.parse(readiness.timestamp) <= 1000;
  const request = confirmationRequest(latestSnapshot?.scenario, fresh ? readiness : null);
  if (!request || !linkConnected) return;
  confirmationBusy = true;
  renderConfirmation(latestSnapshot.scenario);
  try {
    const response = await fetch("/api/atlas/scenario-confirmation", {
      method: "POST",
      headers: { "Content-Type": "application/json", Accept: "application/json" },
      body: JSON.stringify(request),
    });
    const payload = await response.json().catch(() => null);
    if (!response.ok || payload?.confirmed !== true) {
      throw new Error(apiErrorMessage(payload, `Confirmation failed (${response.status}).`));
    }
    confirmationSubmittedKey = confirmationKey(request);
    delete elements.confirmationMessage.dataset.tone;
  } catch (error) {
    elements.confirmationMessage.textContent = error?.message || "Unable to confirm the scenario.";
    elements.confirmationMessage.dataset.tone = "error";
  } finally {
    confirmationBusy = false;
    renderConfirmation(latestSnapshot?.scenario);
  }
}

async function cancelScenario() {
  const scenario = latestSnapshot?.scenario;
  if (!scenario || scenario.state !== "awaiting_confirmation") return;
  await fetch("/api/atlas/scenario-cancellation", {
    method: "POST", headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ run_id: scenario.run_id, scenario_id: scenario.scenario_id }),
  });
}

function renderOperatorLayout(promptId, layout) {
  const layoutId = layout ? promptId : "";
  if (elements.operatorPromptLayout.dataset.promptId === layoutId) return;
  elements.operatorPromptLayout.dataset.promptId = layoutId;
  elements.operatorPromptPanel.classList.toggle("has-layout", Boolean(layout));
  elements.operatorPromptLayout.hidden = !layout || (!layout.rows.length && !layout.omitted);
  replayLayout = layout || null;
  renderMap(latestSnapshot || {});
  if (!layout) return;

  elements.operatorLayoutObjects.replaceChildren(...layout.rows.map(({ name, position, size, yaw }) => {
    const row = document.createElement("tr");
    const object = document.createElement("th");
    object.scope = "row";
    object.textContent = name;
    row.append(object);
    for (const value of [position, size, yaw]) {
      const cell = document.createElement("td");
      cell.textContent = value;
      row.append(cell);
    }
    return row;
  }));
  elements.operatorLayoutOmitted.hidden = layout.omitted === 0;
  elements.operatorLayoutOmitted.textContent = layout.omitted
    ? `${layout.omitted} more ${layout.omitted === 1 ? "object" : "objects"}. Check the remaining objects against the agreed layout.` : "";
}

async function refreshOperatorPrompt() {
  try {
    const response = await fetch("/api/atlas/operator-prompt", { cache: "no-store" });
    if (!response.ok) return;
    const prompt = await response.json();
    const pending = prompt.id && !prompt.answer;
    aaaPromptPending = Boolean(pending && prompt.kind === "aaa");
    operatorPromptBlocksApproval = operatorPromptBlocksConfirmation(prompt, latestSnapshot?.scenario);
    const cancelledBatteryChange = isBatteryChangePrompt(prompt)
      && prompt.answer === "Cancel run" && operatorPromptBlocksApproval;
    elements.operatorPromptPanel.hidden = !pending && !cancelledBatteryChange;
    const layout = pending ? prompt.layout : null;
    renderOperatorLayout(prompt.id, layout);
    renderConnectionState();
    if (cancelledBatteryChange) {
      elements.operatorPromptTitle.textContent = "Run cancelled";
      elements.operatorPromptMessage.textContent = "Atlas will not arm or continue this scenario.";
      elements.operatorPromptChoices.replaceChildren();
      return;
    }
    if (!pending) return;
    elements.operatorPromptTitle.textContent = layout ? "Confirm AAA layout"
      : isBatteryChangePrompt(prompt) ? "Battery change required" : "AAA operator action";
    const message = layout?.message ?? prompt.message;
    elements.operatorPromptMessage.textContent = message;
    elements.operatorPromptChoices.replaceChildren(...prompt.choices.map((choice) => {
      const button = document.createElement("button");
      button.className = "button";
      button.type = "button";
      button.textContent = choice;
      button.addEventListener("click", async () => {
        button.disabled = true;
        try {
          const response = await fetch("/api/atlas/operator-prompt", {
            method: "POST", headers: { "Content-Type": "application/json" },
            body: JSON.stringify({ action: "respond", run_id: prompt.run_id, id: prompt.id, answer: choice }),
          });
          if (!response.ok) throw new Error("Operator response was not accepted.");
          refreshOperatorPrompt();
        } catch (error) {
          button.disabled = false;
          elements.operatorPromptMessage.textContent = `${message} ${error.message}`;
        }
      });
      return button;
    }));
  } catch { /* A dashboard refresh should not interrupt a flight. */ }
}

function applySnapshot(snapshot) {
  if (!snapshot || snapshot.schema_version !== 1) return;
  latestSnapshot = snapshot;
  room = snapshot.room || null;
  renderConnectionState();
  renderMetrics(snapshot);
  renderScenario(snapshot.scenario);
  renderConfirmation(snapshot.scenario);
  renderEvents(snapshot.events || [], snapshot.scenario?.steps || []);
  renderMap(snapshot);
  renderUpdatedAt(snapshot);
}

function renderMetrics(snapshot) {
  const scenario = snapshot.scenario;
  const telemetry = snapshot.telemetry;
  if (scenario) {
    elements.scenarioCount.textContent = `${scenario.scenario_index} / ${scenario.scenario_total}`;
    elements.scenarioName.textContent = scenario.name;
  } else {
    elements.scenarioCount.textContent = "— / —";
    elements.scenarioName.textContent = "No active scenario";
  }

  const position = telemetry?.position;
  const yaw = telemetry?.yaw_deg;
  elements.yawValue.textContent = Number.isFinite(yaw) ? `${yaw.toFixed(1)}°` : "—";
  if (position) {
    elements.positionValue.textContent = `${Number(position.x).toFixed(2)}, ${Number(position.y).toFixed(2)}, ${Number(position.z).toFixed(2)} m`;
    const frameId = position.frame_id || telemetry.frame_id || "unknown";
    elements.positionFrame.textContent = frameId === "map" ? "vicon" : frameId;
  } else {
    elements.positionValue.textContent = "—";
    elements.positionFrame.textContent = "Waiting for position";
  }
}

function renderScenario(scenario) {
  if (!scenario) {
    elements.progressSummary.textContent = "No run data";
    elements.progressFill.style.width = "0%";
    elements.progressTrack.setAttribute("aria-valuemax", "1");
    elements.progressTrack.setAttribute("aria-valuenow", "0");
    elements.progressTrack.setAttribute("aria-valuetext", "No run data");
    elements.currentStepLabel.textContent = "No active step";
    elements.currentStepState.textContent = "—";
    elements.currentStepState.dataset.state = "pending";
    elements.currentStepDot.dataset.state = "pending";
    elements.stepList.replaceChildren(makeEmptyRow("Connect to a drone to see scenario steps."));
    return;
  }
  const completed = scenario.steps.filter((step) => step.state === "completed").length;
  const total = scenario.steps.length;
  const activeStep = scenario.steps.find((step) => step.state === "running")
    || scenario.steps.find((step) => step.state === "failed");
  const progress = total ? Math.round((completed / total) * 100) : 0;
  elements.progressSummary.textContent = `${completed} / ${total}`;
  elements.progressFill.style.width = `${progress}%`;
  elements.progressTrack.setAttribute("aria-valuemax", String(Math.max(total, 1)));
  elements.progressTrack.setAttribute("aria-valuenow", String(completed));
  elements.progressTrack.setAttribute("aria-valuetext", `${completed} of ${total} steps complete`);
  if (activeStep) {
    elements.currentStepLabel.textContent = stepDisplayLabel(activeStep);
    elements.currentStepState.textContent = activeStep.state === "failed" ? "Failed" : "Running";
    elements.currentStepState.dataset.state = activeStep.state;
    elements.currentStepDot.dataset.state = activeStep.state;
  } else if (scenario.state === "failed") {
    elements.currentStepLabel.textContent = "Scenario failed";
    elements.currentStepState.textContent = "Failed";
    elements.currentStepState.dataset.state = "failed";
    elements.currentStepDot.dataset.state = "failed";
  } else if (total > 0 && completed === total) {
    elements.currentStepLabel.textContent = "Scenario complete";
    elements.currentStepState.textContent = "Complete";
    elements.currentStepState.dataset.state = "completed";
    elements.currentStepDot.dataset.state = "completed";
  } else {
    elements.currentStepLabel.textContent = "Waiting for step";
    elements.currentStepState.textContent = "Pending";
    elements.currentStepState.dataset.state = "pending";
    elements.currentStepDot.dataset.state = "pending";
  }
  const rows = scenario.steps.map((step) => {
    const row = document.createElement("li");
    row.className = "step-row";
    row.dataset.state = step.state;
    const indicator = document.createElement("span");
    indicator.className = "step-indicator";
    indicator.setAttribute("aria-hidden", "true");
    indicator.textContent = step.state === "completed" ? "✓" : step.state === "failed" ? "!" : "";
    const label = document.createElement("span");
    label.className = "step-label";
    label.textContent = stepDisplayLabel(step);
    const state = document.createElement("span");
    state.className = "step-state";
    state.textContent = ({ completed: "Completed", running: "Running", failed: "Failed", pending: "Pending" })[step.state] || step.state;
    row.append(indicator, label, state);
    return row;
  });
  elements.stepList.replaceChildren(...(rows.length ? rows : [makeEmptyRow("No steps in this scenario.")]));
}

function renderEvents(events, steps) {
  const visible = events.slice(-12).reverse();
  elements.eventCount.textContent = events.length > visible.length
    ? `Latest ${visible.length} of ${events.length}`
    : `${visible.length} event${visible.length === 1 ? "" : "s"}`;
  const rows = visible.map((event) => {
    const row = document.createElement("li");
    row.className = "event-row";
    if (eventIsError(event)) row.dataset.tone = "error";
    const time = document.createElement("time");
    time.className = "event-time";
    time.dateTime = event.timestamp || "";
    time.textContent = formatClock(event.timestamp);
    const copy = document.createElement("span");
    copy.className = "event-copy";
    copy.textContent = eventDisplayMessage(event, steps);
    row.append(time, copy);
    return row;
  });
  elements.eventList.replaceChildren(...(rows.length ? rows : [makeEmptyRow("Events will appear here when the run starts.")]));
}

function makeEmptyRow(text) {
  const row = document.createElement("li");
  row.className = "empty-row";
  row.textContent = text;
  return row;
}

function renderUpdatedAt(snapshot) {
  const timestamp = snapshot.updated_at || snapshot.telemetry?.timestamp || snapshot.scenario?.timestamp;
  elements.lastUpdated.textContent = timestamp ? `Updated ${formatClock(timestamp)}` : "No telemetry received";
  const age = telemetryAgeSeconds(snapshot.telemetry?.timestamp);
  if (age !== null && age > STALE_AFTER_SECONDS) {
    elements.mapEmpty.hidden = false;
    elements.mapEmpty.textContent = "Telemetry is stale · showing the last received position.";
  }
}

function renderMap(snapshot) {
  const nextRoom = snapshot.room || null;
  if (nextRoom) {
    room = nextRoom;
    const length = Number(room.length_m).toFixed(1);
    const width = Number(room.width_m).toFixed(1);
    const height = Number(room.height_m).toFixed(1);
    elements.roomSize.textContent = `${room.preset || "Room"} · ${length} × ${width} × ${height} m`;
  }

  const telemetry = snapshot.telemetry;
  const position = telemetry?.position;
  const frameMatches = !position || !room?.frame_id || position.frame_id === room.frame_id;
  if (trajectoryResetAfter && Array.isArray(snapshot.trajectory) && snapshot.trajectory.length === 0) {
    trajectoryResetAfter = null;
    sessionStorage.removeItem(trajectoryResetStorageKey());
  }
  const trajectory = trajectoryAfterReset(snapshot.trajectory, trajectoryResetAfter)
    .filter((point) => !room?.frame_id || point.frame_id === room.frame_id);
  elements.clearTrajectory.disabled = trajectory.length === 0;
  const fence = linkConnected ? fenceGeometry(px4Fence, room) : null;
  const layout = replayLayoutGeometry(replayLayout, room);
  elements.fenceLegend.hidden = !fence;
  elements.replayObjectsLegend.hidden = !layout?.objects.length;
  elements.replayTakeoffLegend.hidden = !layout;
  elements.plannedPathLegend.hidden = !layout?.path.length;
  const expectedPath = layout?.pathStatus === "expected";
  elements.plannedPathLabel.textContent = expectedPath ? "Expected path" : "Planned path";
  elements.plannedPathLegend.title = expectedPath ? "Offboard setpoints from the matching Gazebo replay"
    : "Straight segments between declared flight targets";
  elements.mapEmpty.hidden = Boolean(layout || (telemetry && position && frameMatches));
  if (!telemetry) {
    elements.mapEmpty.textContent = "Connect to a drone to show live telemetry.";
  } else if (!frameMatches) {
    elements.mapEmpty.hidden = false;
    elements.mapEmpty.textContent = `Position frame ${position.frame_id} does not match room frame ${room.frame_id}.`;
  } else if (!position) {
    elements.mapEmpty.hidden = false;
    elements.mapEmpty.textContent = "Waiting for a valid drone position.";
  }

  const messages = [];
  if (expectedPath) messages.push("Expected Offboard path from the Gazebo replay. Placement depends on where the pilot enters Offboard.");
  if (layout?.pathStatus === "partial") messages.push("The 3D path shows declared legs and waypoints. Runtime-selected legs are left open.");
  if (layout?.pathStatus === "unavailable") messages.push("The scenario has no declared flight path to preview.");
  if (layout?.pathStatus === "too_large") messages.push("The planned path is too large to preview. Check the agreed route.");
  if (position && !frameMatches) messages.push("Trajectory hidden until the position and room frames match.");
  if (linkConnected && !fence) {
    messages.push(fenceIssue || (px4Fence
      ? "PX4 geofence cannot be shown in this room frame."
      : "Reading PX4 geofence…"));
  }
  elements.mapMessage.textContent = messages.join(" ");

  updatePlanMap(trajectory, position && frameMatches ? position : null, fence, layout);
  updateAltitudeChart(trajectory, position, fence);
  if (sceneBundle && room) updateThreeScene(trajectory, position && frameMatches ? position : null, fence, layout);
}

function clearTrajectory() {
  const lastPoint = latestSnapshot?.trajectory?.at(-1);
  if (!lastPoint?.timestamp || !Number.isFinite(Date.parse(lastPoint.timestamp))) return;
  trajectoryResetAfter = lastPoint.timestamp;
  sessionStorage.setItem(trajectoryResetStorageKey(), trajectoryResetAfter);
  renderMap(latestSnapshot);
}

function placePlanAxis(line, label, origin, end) {
  line.setAttribute("x1", origin.x.toFixed(1));
  line.setAttribute("y1", origin.y.toFixed(1));
  line.setAttribute("x2", end.x.toFixed(1));
  line.setAttribute("y2", end.y.toFixed(1));
  const length = Math.hypot(end.x - origin.x, end.y - origin.y);
  label.setAttribute("x", (end.x + (end.x - origin.x) / length * 12).toFixed(1));
  label.setAttribute("y", (end.y + (end.y - origin.y) / length * 12 + 6).toFixed(1));
}

function replaySvg(tag, attributes, label) {
  const element = document.createElementNS("http://www.w3.org/2000/svg", tag);
  for (const [key, value] of Object.entries(attributes)) element.setAttribute(key, value);
  if (label) element.textContent = label;
  return element;
}

function updatePlanReplayLayout(projector, layout) {
  if (!layout) {
    if (elements.planReplayLayout.childElementCount) elements.planReplayLayout.replaceChildren();
    return;
  }
  const markers = [];
  const takeoff = projector.point(layout.takeoff);
  for (const object of layout.objects) {
    const point = projector.point(object.position);
    const outline = object.outline.map((vertex) => projector.point(vertex));
    const attributes = { class: "replay-obstacle", "data-replay-object": object.name };
    const shape = outline.length
      ? replaySvg("polygon", { ...attributes, points: outline.map(({ x, y }) => `${x},${y}`).join(" ") })
      : replaySvg("circle", { ...attributes, cx: point.x, cy: point.y, r: 4 });
    shape.append(replaySvg("title", {}, outline.length ? `${object.name} footprint` : `${object.name} · size unavailable`));
    const edgeYs = outline.length ? outline.map((vertex) => vertex.y) : [point.y - 4, point.y + 4];
    const labelY = point.y > takeoff.y ? Math.max(...edgeYs) + 15 : Math.min(...edgeYs) - 5;
    markers.push(shape, replaySvg("text", {
      class: "replay-map-label", x: point.x, y: labelY, "text-anchor": "middle",
    }, object.name));
  }
  const heading = projector.point(layout.headingEnd);
  markers.push(
    replaySvg("line", {
      class: "replay-takeoff", x1: takeoff.x, y1: takeoff.y, x2: heading.x, y2: heading.y,
      "marker-end": "url(#map-takeoff-arrow)",
    }),
    replaySvg("circle", { class: "replay-takeoff", cx: takeoff.x, cy: takeoff.y, r: 5 }),
    replaySvg("text", { class: "replay-map-label takeoff", x: takeoff.x + 7, y: takeoff.y + 17 }, "Takeoff"),
  );
  elements.planReplayLayout.replaceChildren(...markers);
}

function updatePlanMap(trajectory, position, fence = null, layout = null) {
  if (!room) return;
  const projector = createPlanProjector(room);
  elements.roomOutline.setAttribute("x", projector.roomLeft);
  elements.roomOutline.setAttribute("y", projector.roomTop);
  elements.roomOutline.setAttribute("width", projector.roomWidth);
  elements.roomOutline.setAttribute("height", projector.roomHeight);
  elements.geofenceArea.setAttribute("points", fence ? projectPoints(fence.polygon, projector) : "");
  elements.trajectoryLine.setAttribute("points", projectPoints(trajectory, projector));
  const axes = viconAxes();
  const origin = projector.point(axes.origin);
  placePlanAxis(elements.planAxisX, elements.planAxisXLabel, origin, projector.point(axes.x));
  placePlanAxis(elements.planAxisY, elements.planAxisYLabel, origin, projector.point(axes.y));
  updatePlanReplayLayout(projector, layout);
  const marker = position ? projector.point(position) : null;
  elements.droneMarker.style.display = marker ? "" : "none";
  if (marker) {
    elements.droneMarker.setAttribute("cx", marker.x.toFixed(1));
    elements.droneMarker.setAttribute("cy", marker.y.toFixed(1));
  }
}

function updateAltitudeChart(trajectory, position, fence = null) {
  if (!room) return;
  const height = 150;
  const roomFloor = Number(room.origin_z_m) || 0;
  const roomCeiling = roomFloor + Number(room.height_m || 10.8);
  const floor = roomFloor;
  const ceiling = roomCeiling;
  const observedAltitudes = trajectory.map((point) => Number(point.z)).filter(Number.isFinite);
  if (position && Number.isFinite(Number(position.z))) observedAltitudes.push(Number(position.z));
  if (fence?.ceilingZ !== null && fence?.ceilingZ !== undefined) observedAltitudes.push(fence.ceilingZ);
  const lower = Math.min(roomFloor, ...observedAltitudes);
  const upper = Math.max(roomCeiling, ...observedAltitudes);
  const range = Math.max(0.1, upper - lower);
  const yForAltitude = (altitude) => 10 + ((upper - altitude) / range) * (height - 20);
  elements.altitudeFloor.setAttribute("y1", yForAltitude(floor));
  elements.altitudeFloor.setAttribute("y2", yForAltitude(floor));
  elements.altitudeCeiling.setAttribute("y1", yForAltitude(ceiling));
  elements.altitudeCeiling.setAttribute("y2", yForAltitude(ceiling));
  if (fence?.ceilingZ == null) {
    elements.geofenceCeiling.setAttribute("hidden", "");
  } else {
    elements.geofenceCeiling.removeAttribute("hidden");
    elements.geofenceCeiling.setAttribute("y1", yForAltitude(fence.ceilingZ));
    elements.geofenceCeiling.setAttribute("y2", yForAltitude(fence.ceilingZ));
  }
  elements.altitudeLine.setAttribute(
    "points",
    altitudePolyline(
      trajectory,
      { ...room, origin_z_m: lower, height_m: range },
    ),
  );
  elements.altitudeCurrent.textContent = position ? `${Number(position.z).toFixed(2)} m` : "— m";
  elements.altitudeLimits.textContent = `Room ${roomFloor.toFixed(1)}–${roomCeiling.toFixed(1)} m`
    + (fence?.ceilingZ != null ? ` · PX4 ceiling ${fence.ceilingZ.toFixed(1)} m` : "");
}

function createThreeScene() {
  const context = elements.mapCanvas.getContext("2d");
  if (!context) {
    elements.mapEmpty.hidden = false;
    elements.mapEmpty.textContent = "Three-dimensional view is unavailable in this browser.";
    return;
  }
  sceneBundle = {
    context,
    camera: { ...DEFAULT_MAP_CAMERA },
    roomCamera: null,
    layoutPromptId: null,
    autoFrameLayout: false,
    model: { trajectory: [], position: null, fence: null, layout: null },
  };
  const resize = new ResizeObserver(() => resizeThreeScene());
  resize.observe(elements.map3d);
  resizeThreeScene();
  enableMapOrbitControls();
}

function resizeThreeScene() {
  const bounds = elements.mapCanvas.getBoundingClientRect();
  if (bounds.width <= 0 || bounds.height <= 0) return;
  const scale = Math.min(window.devicePixelRatio || 1, 2);
  const width = Math.round(bounds.width * scale);
  const height = Math.round(bounds.height * scale);
  if (elements.mapCanvas.width !== width || elements.mapCanvas.height !== height) {
    elements.mapCanvas.width = width;
    elements.mapCanvas.height = height;
  }
  sceneBundle?.context.setTransform(scale, 0, 0, scale, 0, 0);
  drawThreeScene();
}

function updateThreeScene(trajectory, position, fence, layout) {
  if (!sceneBundle || !room) return;
  sceneBundle.model = { trajectory, position, fence, layout };
  const promptId = layout ? elements.operatorPromptLayout.dataset.promptId : null;
  if (promptId !== sceneBundle.layoutPromptId) {
    if (layout) {
      sceneBundle.roomCamera ??= { ...sceneBundle.camera };
    } else if (sceneBundle.roomCamera) {
      sceneBundle.camera = sceneBundle.roomCamera;
      sceneBundle.roomCamera = null;
    }
    sceneBundle.layoutPromptId = promptId;
    sceneBundle.autoFrameLayout = Boolean(layout);
  }
  drawThreeScene();
}

function drawThreeScene() {
  if (!sceneBundle || !room) return;
  const { context, model } = sceneBundle;
  const bounds = elements.mapCanvas.getBoundingClientRect();
  const width = bounds.width;
  const height = bounds.height;
  if (width <= 0 || height <= 0) return;

  const length = Number(room.length_m);
  const roomWidth = Number(room.width_m);
  const roomHeight = Number(room.height_m);
  const fenceHeight = model.fence?.ceilingZ != null
    ? model.fence.ceilingZ - (Number(room.origin_z_m) || 0) : 0;
  const maxDimension = Math.max(length, roomWidth, roomHeight, fenceHeight);
  const cameraDistance = maxDimension * 1.9;
  if (sceneBundle.autoFrameLayout && model.layout) {
    const points = [model.layout.takeoff, model.layout.headingEnd, ...model.layout.path.flat(),
      ...model.layout.objects.flatMap((object) => object.vertices.length ? object.vertices : [object.position])];
    sceneBundle.camera = fitReplayCamera(sceneBundle.camera, points.map((point) => transformToRoom(point, room)),
      width, height, cameraDistance, { min: MIN_MAP_ZOOM, max: MAX_MAP_ZOOM });
  }
  const camera = sceneBundle.camera;
  // Aim lower for the room overview to leave space for the near floor edge in perspective.
  const target = camera.target ?? { x: 0, y: 0, z: Math.max(roomHeight, fenceHeight) * 0.35 };
  const project = createPerspectiveProjector(camera, target, width, height, cameraDistance);

  context.clearRect(0, 0, width, height);
  context.fillStyle = themeColor("--map-bg");
  context.fillRect(0, 0, width, height);

  const gridColor = themeColor("--map-grid");
  context.lineWidth = 1;
  for (let x = -Math.floor(length / 2); x <= Math.floor(length / 2); x += 2) {
    draw3dLine(context, project, [{ x, y: -roomWidth / 2, z: 0.015 }, { x, y: roomWidth / 2, z: 0.015 }], gridColor);
  }
  for (let y = -Math.floor(roomWidth / 2); y <= Math.floor(roomWidth / 2); y += 2) {
    draw3dLine(context, project, [{ x: -length / 2, y, z: 0.015 }, { x: length / 2, y, z: 0.015 }], gridColor);
  }

  const fenceBase = model.fence?.polygon
    .map((point) => transformToRoom(point, room)).filter(Boolean) || [];
  const fenceTop = model.fence?.ceilingZ != null
    ? model.fence.polygon.map((point) => transformToRoom(
      { ...point, z: model.fence.ceilingZ }, room,
    )).filter(Boolean) : [];
  if (fenceBase.length >= 3) {
    draw3dFill(context, project, fenceBase, themeColor("--map-flight-area"));
    if (fenceTop.length === fenceBase.length) {
      for (let index = 0; index < fenceBase.length; index += 1) {
        const next = (index + 1) % fenceBase.length;
        draw3dFill(context, project,
          [fenceBase[index], fenceBase[next], fenceTop[next], fenceTop[index]],
          themeColor("--map-flight-wall"));
      }
      draw3dFill(context, project, fenceTop, themeColor("--map-flight-wall"));
    }
  }

  const roomCorners = [
    { x: -length / 2, y: -roomWidth / 2, z: 0 },
    { x: length / 2, y: -roomWidth / 2, z: 0 },
    { x: length / 2, y: roomWidth / 2, z: 0 },
    { x: -length / 2, y: roomWidth / 2, z: 0 },
    { x: -length / 2, y: -roomWidth / 2, z: roomHeight },
    { x: length / 2, y: -roomWidth / 2, z: roomHeight },
    { x: length / 2, y: roomWidth / 2, z: roomHeight },
    { x: -length / 2, y: roomWidth / 2, z: roomHeight },
  ];
  const boxEdges = [[0, 1], [1, 2], [2, 3], [3, 0], [4, 5], [5, 6], [6, 7], [7, 4], [0, 4], [1, 5], [2, 6], [3, 7]];
  draw3dEdges(context, project, roomCorners, boxEdges, themeColor("--map-room"), 1.3);
  if (fenceBase.length >= 3) {
    const fenceColor = themeColor("--map-fence");
    const secondaryFenceColor = themeColor("--map-fence-secondary");
    draw3dLine(context, project, [...fenceBase, fenceBase[0]], fenceColor, 1.25, [5, 5]);
    if (fenceTop.length === fenceBase.length) {
      draw3dLine(context, project, [...fenceTop, fenceTop[0]], secondaryFenceColor, 1, [5, 5]);
      for (let index = 0; index < fenceBase.length; index += 1) {
        draw3dLine(context, project, [fenceBase[index], fenceTop[index]], secondaryFenceColor, 1);
      }
    }
  }

  const axes = viconAxes();
  const origin = transformToRoom(axes.origin, room);
  draw3dAxis(context, project, origin, transformToRoom(axes.x, room), themeColor("--axis-x"), "X");
  draw3dAxis(context, project, origin, transformToRoom(axes.y, room), themeColor("--axis-y"), "Y");
  draw3dAxis(context, project, origin, transformToRoom(axes.z, room), themeColor("--axis-z"), "Z");
  if (model.layout) draw3dReplayLayout(context, project, model.layout, boxEdges);

  const trajectory = model.trajectory
    .map((point) => transformToRoom(point, room))
    .filter(Boolean);
  if (trajectory.length > 1) {
    draw3dLine(context, project, trajectory, themeColor("--map-route"), 1.8);
  }

  if (model.position) {
    const localPosition = transformToRoom(model.position, room);
    const marker = localPosition ? project(localPosition) : null;
    if (marker) {
      context.beginPath();
      context.fillStyle = themeColor("--map-marker-halo");
      context.arc(marker.x, marker.y, 12, 0, Math.PI * 2);
      context.fill();
      context.beginPath();
      context.fillStyle = themeColor("--accent");
      context.strokeStyle = themeColor("--map-marker-ring");
      context.lineWidth = 2;
      context.arc(marker.x, marker.y, 5, 0, Math.PI * 2);
      context.fill();
      context.stroke();
    }
  }
}

function draw3dReplayLayout(context, project, layout, boxEdges) {
  const obstacleColor = themeColor("--map-replay-obstacle");
  const takeoffColor = themeColor("--map-replay-takeoff");
  const pathColor = themeColor("--map-planned-path");
  const background = themeColor("--map-bg");
  const fill = themeColor("--map-replay-fill");
  for (const segment of layout.path) {
    const local = segment.map((point) => transformToRoom(point, room));
    if (local.length > 1) draw3dLine(context, project, local, pathColor, 2, [7, 5]);
    for (const point of local.map(project).filter(Boolean)) drawReplayDot(context, point, pathColor, background);
  }
  for (const object of layout.objects) {
    const outline = object.vertices.map((vertex) => transformToRoom(vertex, room));
    if (outline.length) {
      draw3dFill(context, project, outline.slice(4), fill);
      draw3dEdges(context, project, outline, boxEdges, obstacleColor, 1.2);
    }
    const position = transformToRoom(object.position, room);
    const label = project({ ...position, z: Math.max(position.z, ...outline.map((vertex) => vertex.z)) });
    if (!label) continue;
    if (!outline.length) drawReplayDot(context, label, obstacleColor, background);
    context.font = "600 11px ui-sans-serif, system-ui, sans-serif";
    context.lineWidth = 3;
    context.strokeStyle = background;
    context.fillStyle = obstacleColor;
    context.strokeText(object.name, label.x + 6, label.y - 5);
    context.fillText(object.name, label.x + 6, label.y - 5);
  }
  const takeoff = transformToRoom(layout.takeoff, room);
  const heading = transformToRoom(layout.headingEnd, room);
  draw3dAxis(context, project, takeoff, heading, takeoffColor, "Takeoff");
  const marker = project(takeoff);
  if (marker) drawReplayDot(context, marker, takeoffColor, background);
}

function drawReplayDot(context, point, color, background) {
  context.beginPath();
  context.arc(point.x, point.y, 4, 0, Math.PI * 2);
  context.fillStyle = background;
  context.strokeStyle = color;
  context.lineWidth = 1.5;
  context.fill();
  context.stroke();
}

function draw3dLine(context, project, points, color, lineWidth = 1, dash = []) {
  const projected = points.map(project);
  if (projected.some((point) => !point)) return;
  context.beginPath();
  context.moveTo(projected[0].x, projected[0].y);
  for (const point of projected.slice(1)) context.lineTo(point.x, point.y);
  context.strokeStyle = color;
  context.lineWidth = lineWidth;
  context.lineJoin = "round";
  context.lineCap = "round";
  context.setLineDash(dash);
  context.stroke();
  context.setLineDash([]);
}

function draw3dAxis(context, project, origin, end, color, label) {
  const from = project(origin);
  const to = project(end);
  if (!from || !to) return;
  draw3dLine(context, project, [origin, end], color, 1.5);
  const angle = Math.atan2(to.y - from.y, to.x - from.x);
  context.beginPath();
  context.moveTo(to.x, to.y);
  context.lineTo(to.x - 6 * Math.cos(angle - 0.5), to.y - 6 * Math.sin(angle - 0.5));
  context.lineTo(to.x - 6 * Math.cos(angle + 0.5), to.y - 6 * Math.sin(angle + 0.5));
  context.closePath();
  context.fillStyle = color;
  context.fill();
  const labelX = to.x + 8 * Math.cos(angle);
  const labelY = to.y + 8 * Math.sin(angle) + 3;
  context.font = "600 10px ui-sans-serif, system-ui, sans-serif";
  context.lineWidth = 2;
  context.strokeStyle = themeColor("--map-bg");
  context.strokeText(label, labelX, labelY);
  context.fillText(label, labelX, labelY);
}

function draw3dFill(context, project, points, color) {
  const projected = points.map(project);
  if (projected.some((point) => !point)) return;
  context.beginPath();
  context.moveTo(projected[0].x, projected[0].y);
  for (const point of projected.slice(1)) context.lineTo(point.x, point.y);
  context.closePath();
  context.fillStyle = color;
  context.fill();
}

function draw3dEdges(context, project, vertices, edges, color, lineWidth) {
  for (const [start, end] of edges) {
    draw3dLine(context, project, [vertices[start], vertices[end]], color, lineWidth);
  }
}

function zoomThreeScene(factor, anchorX, anchorY) {
  if (!sceneBundle) return;
  sceneBundle.autoFrameLayout = false;
  const bounds = elements.mapCanvas.getBoundingClientRect();
  const centerX = bounds.width / 2;
  const centerY = bounds.height / 2;
  const x = anchorX ?? centerX;
  const y = anchorY ?? centerY;
  const camera = sceneBundle.camera;
  const nextZoom = Math.max(MIN_MAP_ZOOM, Math.min(MAX_MAP_ZOOM, camera.zoom * factor));
  const ratio = nextZoom / camera.zoom;
  camera.panX = x - centerX - (x - centerX - camera.panX) * ratio;
  camera.panY = y - centerY - (y - centerY - camera.panY) * ratio;
  camera.zoom = nextZoom;
  drawThreeScene();
}

function enableMapOrbitControls() {
  let drag = null;
  elements.mapCanvas.addEventListener("contextmenu", (event) => event.preventDefault());
  elements.mapCanvas.addEventListener("pointerdown", (event) => {
    if (drag || (event.button !== 0 && event.button !== 2)) return;
    drag = {
      pointerId: event.pointerId,
      x: event.clientX,
      y: event.clientY,
      panning: event.button === 2 || event.shiftKey,
    };
    elements.mapCanvas.setPointerCapture(event.pointerId);
    elements.mapCanvas.style.cursor = drag.panning ? "move" : "grabbing";
  });
  elements.mapCanvas.addEventListener("pointermove", (event) => {
    if (drag?.pointerId !== event.pointerId || !sceneBundle) return;
    const deltaX = event.clientX - drag.x;
    const deltaY = event.clientY - drag.y;
    if (!deltaX && !deltaY) return;
    sceneBundle.autoFrameLayout = false;
    drag.x = event.clientX;
    drag.y = event.clientY;
    if (drag.panning) {
      sceneBundle.camera.panX += deltaX;
      sceneBundle.camera.panY += deltaY;
    } else {
      sceneBundle.camera.azimuth -= deltaX * 0.008;
      sceneBundle.camera.elevation = Math.max(-0.05, Math.min(1.35, sceneBundle.camera.elevation + deltaY * 0.006));
    }
    drawThreeScene();
  });
  const stopDrag = (event) => {
    if (drag?.pointerId !== event.pointerId) return;
    drag = null;
    elements.mapCanvas.style.cursor = "grab";
  };
  elements.mapCanvas.addEventListener("pointerup", stopDrag);
  elements.mapCanvas.addEventListener("pointercancel", stopDrag);
  elements.mapCanvas.addEventListener("lostpointercapture", stopDrag);
  elements.mapCanvas.addEventListener("wheel", (event) => {
    event.preventDefault();
    const bounds = elements.mapCanvas.getBoundingClientRect();
    zoomThreeScene(event.deltaY < 0 ? 1.12 : 1 / 1.12, event.clientX - bounds.left, event.clientY - bounds.top);
  }, { passive: false });
  elements.mapCanvas.addEventListener("dblclick", () => {
    if (!sceneBundle) return;
    sceneBundle.camera = { ...DEFAULT_MAP_CAMERA };
    sceneBundle.autoFrameLayout = Boolean(sceneBundle.model.layout);
    drawThreeScene();
  });
  elements.mapCanvas.addEventListener("keydown", (event) => {
    if (!sceneBundle) return;
    const camera = sceneBundle.camera;
    if (event.key === "ArrowLeft") camera.azimuth -= 0.12;
    else if (event.key === "ArrowRight") camera.azimuth += 0.12;
    else if (event.key === "ArrowUp") camera.elevation = Math.min(1.35, camera.elevation + 0.08);
    else if (event.key === "ArrowDown") camera.elevation = Math.max(-0.05, camera.elevation - 0.08);
    else if (event.key === "+" || event.key === "=") {
      event.preventDefault();
      zoomThreeScene(1.2);
      return;
    } else if (event.key === "-") {
      event.preventDefault();
      zoomThreeScene(1 / 1.2);
      return;
    } else return;
    event.preventDefault();
    sceneBundle.autoFrameLayout = false;
    drawThreeScene();
  });
  elements.mapCanvas.style.cursor = "grab";
}

function setMapView(view) {
  const is3d = view === "3d";
  elements.map3d.hidden = !is3d;
  elements.map2d.hidden = is3d;
  document.querySelectorAll("[data-map-view]").forEach((button) => {
    const active = button.dataset.mapView === view;
    button.classList.toggle("is-active", active);
    button.setAttribute("aria-pressed", String(active));
  });
  if (is3d && sceneBundle) resizeThreeScene();
}

document.querySelectorAll("[data-map-view]").forEach((button) => {
  button.addEventListener("click", () => setMapView(button.dataset.mapView));
});
applyTheme(document.documentElement.dataset.theme === "light" ? "light" : "dark");
elements.lightMode.addEventListener("change", () => {
  const theme = elements.lightMode.checked ? "light" : "dark";
  applyTheme(theme);
  localStorage.setItem("atlas-theme", theme);
});
elements.connectForm.addEventListener("submit", connectToDrone);
elements.confirmScenario.addEventListener("click", confirmScenario);
elements.cancelScenario.addEventListener("click", cancelScenario);
elements.clearTrajectory.addEventListener("click", clearTrajectory);
refreshOperatorPrompt();
window.setInterval(refreshOperatorPrompt, 1000);
followDashboardBridge(true);
window.setInterval(followDashboardBridge, 1000);
updatePlanMap([], null);
updateAltitudeChart([], null);
createThreeScene();
staleTimer = window.setInterval(() => {
  renderConnectionState();
  refreshViewerProbe("fence");
  refreshViewerProbe("rc");
  if (latestSnapshot?.scenario?.state === "arming" || latestSnapshot?.scenario?.state === "awaiting_confirmation") {
    renderConfirmation(latestSnapshot.scenario);
  }
  if (latestSnapshot) {
    const age = telemetryAgeSeconds(latestSnapshot.telemetry?.timestamp);
    if (age !== null && age > STALE_AFTER_SECONDS) {
      elements.mapEmpty.hidden = false;
      elements.mapEmpty.textContent = "Telemetry is stale · showing the last received position.";
    }
  }
}, 500);
window.addEventListener("beforeunload", () => {
  if (eventSource) eventSource.close();
  if (staleTimer) window.clearInterval(staleTimer);
});
