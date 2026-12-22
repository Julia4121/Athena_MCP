import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { TransformControls } from "three/addons/controls/TransformControls.js";
import { CSS2DObject, CSS2DRenderer } from "three/addons/renderers/CSS2DRenderer.js";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";
import { DRONE_SDF_GENERATED_MESSAGE, sdfGenerationUrl } from "../shared/sdf_handoff.mjs";

const DRONE_MODELS = {
  x500: { label: "X500", url: "/models/x500.glb" },
  dev_drone: { label: "Dev drone", url: "/models/dev_drone.glb" },
};

// The generated GLB uses glTF coordinates: +Y is up, +X is forward, and Z is
// the lateral axis. Sensor positions are intentionally approximate until each
// payload has a physical mounting specification.
const DEFAULT_SENSORS = [
  {
    id: "imu",
    label: "IMU",
    description: "Motion and acceleration",
    icon: "IM",
    color: "#f5c45f",
    position: [0, 0.233, 0],
    rotation: [0, 0, 0],
    size: [0.02, 0.005, 0.02],
    labelOffset: [0, 0.001, -0.04],
  },
  {
    id: "magnetometer",
    label: "Magnetometer",
    description: "Magnetic heading",
    icon: "MG",
    color: "#a98bff",
    position: [0.023, 0.233, 0],
    rotation: [0, 0, 0],
    size: [0.02, 0.008, 0.02],
    labelOffset: [0.04, 0.001, -0.01],
  },
];

const OPTIONAL_SENSORS = [
  {
    id: "barometer",
    label: "Barometer",
    description: "Air pressure and height",
    icon: "BA",
    color: "#5bd6d6",
    position: [-0.015, 0.233, 0],
    rotation: [0, 0, 0],
    size: [0.007, 0.007, 0.007],
    labelOffset: [-0.04, 0.001, 0.01],
  },
  {
    id: "rgb-camera",
    label: "OV9281 mono camera",
    description: "640 × 400 at 20 Hz",
    icon: "CAM",
    color: "#ffae6b",
    position: [0.14, 0.238, 0.004],
    rotation: [0, 0, 0],
    size: [0.015, 0.015, 0.015],
  },
  {
    id: "thermal-camera",
    label: "Lepton 3.5 thermal camera",
    description: "160 × 120 at 8.7 Hz",
    icon: "TH",
    color: "#f27f93",
    position: [0.14, 0.253, 0.004],
    rotation: [0, 0, 0],
    size: [0.015, 0.015, 0.015],
  },
  {
    id: "altimeter",
    label: "Altimeter",
    description: "Altitude measurement",
    icon: "AL",
    color: "#b894ff",
    position: [0.025, 0.175, 0],
    rotation: [0, 0, -Math.PI / 2],
    size: [0.01, 0.01, 0.01],
  },
  {
    id: "lidar",
    label: "Lidar",
    description: "3D distance scanning",
    icon: "LI",
    color: "#71d7a1",
    position: [0, 0.293, 0],
    rotation: [0, 0, 0],
    size: [0.04, 0.025, 0.04],
  },
  {
    id: "gps",
    label: "GPS",
    description: "Global positioning",
    icon: "GP",
    color: "#7fafff",
    position: [0, 0.32, 0],
    rotation: [0, 0, 0],
    size: [0.02, 0.007, 0.02],
  },
  {
    id: "rangefinder",
    label: "Rangefinder",
    description: "Point distance sensing",
    icon: "RF",
    color: "#f2d16c",
    position: [0.14, 0.24, -0.01],
    rotation: [0, 0, 0],
    size: [0.01, 0.02, 0.007],
  },
  {
    id: "radar_front",
    label: "Radar_front",
    description: "All-weather detection",
    icon: "RAF",
    color: "#73c3ff",
    position: [0.14, 0.22, 0],
    rotation: [0, 0, 0],
    size: [0.004, 0.01, 0.02],
  },
    {
    id: "radar_top",
    label: "Radar_top",
    description: "All-weather detection",
    icon: "RAT",
    color: "#73c3ff",
    position: [0.03, 0.28, 0],
    rotation: [0, 0, Math.PI / 2],
    size: [0.004, 0.01, 0.02],
  },
    {
    id: "radar_left",
    label: "Radar_left",
    description: "All-weather detection",
    icon: "RAL",
    color: "#73c3ff",
    position: [0, 0.24, -0.07],
    rotation: [Math.PI / 4, Math.PI / 2, 0],
    size: [0.004, 0.01, 0.02],
  },
      {
    id: "radar_right",
    label: "Radar_right",
    description: "All-weather detection",
    icon: "RAR",
    color: "#73c3ff",
    position: [0, 0.24, 0.07],
    rotation: [-Math.PI / 4, -Math.PI / 2, 0],
    size: [0.004, 0.01, 0.02],
  },
];

const ALL_SENSORS = [...DEFAULT_SENSORS, ...OPTIONAL_SENSORS];
const DEFAULT_SENSOR_IDS = new Set(DEFAULT_SENSORS.map((sensor) => sensor.id));

// Convert stock Dev drone sensor poses to the preview frame with
// (x, z + 0.058, -y). The remaining positions are suggested mount points.
const DEV_DRONE_SENSOR_POSITIONS = {
  imu: [0, 0.051, 0],
  magnetometer: [0.023, 0.051, 0],
  barometer: [-0.015, 0.051, 0],
  "rgb-camera": [0.122, 0.0845, 0.000105],
  gps: [0, 0.138, 0],
  "thermal-camera": [0.123, 0.105, 0],
  altimeter: [0.025, 0.027, 0],
  lidar: [0, 0.156, 0],
  rangefinder: [0.124, 0.08, -0.02],
  radar_front: [0.124, 0.066, 0],
  radar_top: [0.03, 0.15, 0],
  radar_left: [0, 0.08, -0.07],
  radar_right: [0, 0.08, 0.07],
};
const SENSOR_UPDATE_RATE_DEFAULTS = {
  imu: 250,
  magnetometer: 100,
  barometer: 50,
  gps: 30,
  "rgb-camera": 20,
  "thermal-camera": 8.7,
  lidar: 10,
  altimeter: 30,
  rangefinder: 30,
  radar_front: 30,
  radar_top: 30,
  radar_left: 30,
  radar_right: 30,
};
const CAMERA_VIEWS = {
  front: { direction: [1, 0, 0], up: [0, 1, 0] },
  back: { direction: [-1, 0, 0], up: [0, 1, 0] },
  left: { direction: [0, 0, -1], up: [0, 1, 0] },
  right: { direction: [0, 0, 1], up: [0, 1, 0] },
  top: { direction: [0, 1, 0], up: [0, 0, -1] },
  bottom: { direction: [0, -1, 0], up: [0, 0, 1] },
  isometric: { direction: [0.95, 0.68, 1.1], up: [0, 1, 0] },
};

const SENSOR_CONFIGURATION_FIELDS = {
  camera: [
    {
      key: "imageFormat",
      label: "Image format",
      type: "select",
      options: ["R8G8B8", "B8G8R8", "L8", "L16"],
    },
    {
      key: "horizontalFov",
      label: "Horizontal FOV",
      unit: "°",
      min: 1,
      max: 179,
      step: 0.01,
    },
    {
      key: "resolutionWidth",
      label: "Resolution width",
      unit: "px",
      min: 1,
      step: 1,
    },
    {
      key: "resolutionHeight",
      label: "Resolution height",
      unit: "px",
      min: 1,
      step: 1,
    },
    {
      key: "nearClip",
      label: "Near clipping plane",
      unit: "m",
      min: 0.001,
      step: 0.01,
    },
    {
      key: "farClip",
      label: "Far clipping plane",
      unit: "m",
      min: 0.01,
      step: 0.1,
    },
  ],
  lidar: [
    {
      key: "horizontalFov",
      label: "Horizontal FOV",
      unit: "°",
      min: 0,
      max: 360,
      step: 1,
    },
    {
      key: "verticalFov",
      label: "Vertical FOV",
      unit: "°",
      min: 0,
      max: 180,
      step: 1,
    },
    {
      key: "horizontalSamples",
      label: "Horizontal samples",
      min: 1,
      step: 1,
    },
    {
      key: "verticalSamples",
      label: "Vertical samples",
      min: 1,
      step: 1,
    },
    { key: "minRange", label: "Minimum range", unit: "m", min: 0.001, step: 0.01 },
    { key: "maxRange", label: "Maximum range", unit: "m", min: 0.01, step: 0.1 },
    {
      key: "rangeResolution",
      label: "Range resolution",
      unit: "m",
      min: 0.0001,
      step: 0.001,
    },
  ],
  range: [
    { key: "minRange", label: "Minimum range", unit: "m", min: 0.001, step: 0.01 },
    { key: "maxRange", label: "Maximum range", unit: "m", min: 0.01, step: 0.1 },
    {
      key: "rangeResolution",
      label: "Range resolution",
      unit: "m",
      min: 0.0001,
      step: 0.001,
    },
  ],
  radar: [
    { key: "minRange", label: "Minimum range", unit: "m", min: 0.001, step: 0.01 },
    { key: "maxRange", label: "Maximum range", unit: "m", min: 0.01, step: 0.1 },
    {
      key: "horizontalFov",
      label: "Horizontal FOV",
      unit: "°",
      min: 0,
      max: 360,
      step: 1,
    },
    {
      key: "verticalFov",
      label: "Vertical FOV",
      unit: "°",
      min: 0,
      max: 180,
      step: 1,
    },
    {
      key: "rangeResolution",
      label: "Range resolution",
      unit: "m",
      min: 0.0001,
      step: 0.001,
    },
    {
      key: "angularResolution",
      label: "Angular resolution",
      unit: "°",
      min: 0.01,
      max: 180,
      step: 0.01,
    },
  ],
};

const SENSOR_CONFIGURATION_DEFAULTS = {
  camera: {
    imageFormat: "L8",
    horizontalFov: 93.48,
    resolutionWidth: 640,
    resolutionHeight: 400,
    nearClip: 0.1,
    farClip: 100,
  },
  lidar: {
    horizontalFov: 360,
    verticalFov: 0,
    horizontalSamples: 640,
    verticalSamples: 1,
    minRange: 0.1,
    maxRange: 10,
    rangeResolution: 0.01,
  },
  range: {
    minRange: 0.1,
    maxRange: 10,
    rangeResolution: 0.01,
  },
  radar: {
    minRange: 0.1,
    maxRange: 10,
    horizontalFov: 120,
    verticalFov: 30,
    rangeResolution: 0.01,
    angularResolution: 1,
  },
};

function getSensorConfigurationType(definition) {
  if (["rgb-camera", "thermal-camera"].includes(definition.id)) {
    return "camera";
  }
  if (definition.id === "lidar") return "lidar";
  if (["altimeter", "rangefinder"].includes(definition.id)) return "range";
  if (definition.id.startsWith("radar")) return "radar";
  return null;
}

function createSensorConfiguration(definition, modelId) {
  const type = getSensorConfigurationType(definition);
  const configuration = {
    updateRate: SENSOR_UPDATE_RATE_DEFAULTS[definition.id] ?? 30,
    ...(type ? SENSOR_CONFIGURATION_DEFAULTS[type] : {}),
  };
  if (definition.id === "thermal-camera") {
    Object.assign(configuration, { imageFormat: "L16", horizontalFov: 57, resolutionWidth: 160, resolutionHeight: 120 });
  }
  if (modelId === "dev_drone" && definition.id === "rgb-camera") {
    configuration.nearClip = 0.05;
  }
  return configuration;
}

const elements = {
  modelSelect: document.querySelector("#drone-model"),
  previewTitle: document.querySelector("#preview-title"),
  defaultSensors: document.querySelector("#default-sensors"),
  optionalSensors: document.querySelector("#optional-sensors"),
  sensorCount: document.querySelector("#sensor-count"),
  activeSensors: document.querySelector("#active-sensors"),
  canvas: document.querySelector("#preview-canvas"),
  previewStage: document.querySelector("#preview-stage"),
  loadingOverlay: document.querySelector("#loading-overlay"),
  loadingLabel: document.querySelector("#loading-label"),
  previewError: document.querySelector("#preview-error"),
  previewErrorDetail: document.querySelector("#preview-error-detail"),
  previewStatus: document.querySelector("#preview-status"),
  previewStatusLabel: document.querySelector("#preview-status-label"),
  previewLegend: document.querySelector("#preview-legend"),
  modeButtons: [...document.querySelectorAll("[data-transform-mode]")],
  viewButtons: [...document.querySelectorAll("[data-camera-view]")],
  selectedPanel: document.querySelector("#selected-sensor-panel"),
  selectedTitle: document.querySelector("#selected-sensor-title"),
  selectedKind: document.querySelector("#selected-sensor-kind"),
  radarOrientationPanel: document.querySelector("#radar-orientation-panel"),
  radarOrientationInputs: {
    y: document.querySelector("#radar-rotation-y"),
    z: document.querySelector("#radar-rotation-z"),
  },
  radarOrientationValues: {
    y: document.querySelector("#radar-rotation-y-value"),
    z: document.querySelector("#radar-rotation-z-value"),
  },
  selectedConfigurationPanel: document.querySelector("#selected-sensor-configuration"),
  selectedConfigurationFields: document.querySelector("#sensor-configuration-fields"),
  sensorJson: document.querySelector("#sensor-json"),
  copyJson: document.querySelector("#copy-json"),
  generateSdf: document.querySelector("#generate-sdf"),
  sdfStatus: document.querySelector("#sdf-status"),
};

let selectedModel = "x500";
let sensorVisuals = new Map();
const raycaster = new THREE.Raycaster();
const pointer = new THREE.Vector2();
let renderer;
let transformControls;
let orbitControls;
let selectedSensorId = null;
let transformMode = "translate";
let gizmoInteraction = false;
let pointerDownPosition = null;
let setPreviewCameraView = null;
let selectedConfigurationInputs = new Map();

function createTextElement(tagName, className, text) {
  const element = document.createElement(tagName);
  element.className = className;
  element.textContent = text;
  return element;
}

function setPreviewStatus(label, state) {
  elements.previewStatus.dataset.state = state;
  elements.previewStatusLabel.textContent = label;
}

function setActiveCameraView(viewId) {
  elements.viewButtons.forEach((button) => {
    const isActive = button.dataset.cameraView === viewId;
    button.classList.toggle("active", isActive);
    button.setAttribute("aria-pressed", String(isActive));
  });
}

function createSensorCopy(definition) {
  const copy = document.createElement("span");
  copy.className = "sensor-copy";
  copy.append(
    createTextElement("strong", "", definition.label),
    createTextElement("span", "", definition.description),
  );
  return copy;
}

function getSensorColor(definition) {
  return definition.color || "#aaaab0";
}

function updatePreviewLegend(activeDefinitions = getActiveDefinitions()) {
  elements.previewLegend.replaceChildren();
  for (const definition of activeDefinitions) {
    const item = createTextElement("span", "legend-item", definition.label);
    const swatch = createTextElement("i", "legend-swatch", "");
    swatch.style.background = getSensorColor(definition);
    swatch.setAttribute("aria-hidden", "true");
    item.prepend(swatch);
    elements.previewLegend.append(item);
  }
}

function makeSelectableRow(definition, className) {
  const item = document.createElement("div");
  item.className = `${className} selectable-sensor`;
  item.dataset.sensorId = definition.id;
  item.tabIndex = 0;
  item.setAttribute("role", "button");
  item.setAttribute("aria-pressed", "false");
  item.addEventListener("click", () => selectSensor(definition.id));
  item.addEventListener("keydown", (event) => {
    if (event.key === "Enter" || event.key === " ") {
      event.preventDefault();
      selectSensor(definition.id);
    }
  });
  return item;
}

function renderDefaultSensorList() {
  for (const definition of DEFAULT_SENSORS) {
    const item = makeSelectableRow(definition, "sensor-item");
    const icon = createTextElement("span", "sensor-icon", definition.icon);
    icon.style.setProperty("--sensor-color", getSensorColor(definition));
    icon.setAttribute("aria-hidden", "true");
    const lock = createTextElement("span", "lock-mark", "Included");
    item.append(icon, createSensorCopy(definition), lock);
    elements.defaultSensors.append(item);
  }
}

function renderOptionalSensorList() {
  for (const definition of OPTIONAL_SENSORS) {
    const label = document.createElement("label");
    label.className = "option-card";
    label.dataset.sensorId = definition.id;
    label.htmlFor = `sensor-${definition.id}`;

    const input = document.createElement("input");
    input.type = "checkbox";
    input.id = `sensor-${definition.id}`;
    input.name = "sensors";
    input.value = definition.id;

    const checkmark = createTextElement("span", "checkbox-box", "✓");
    checkmark.setAttribute("aria-hidden", "true");
    const icon = createTextElement("span", "sensor-icon", definition.icon);
    icon.style.setProperty("--sensor-color", getSensorColor(definition));
    icon.setAttribute("aria-hidden", "true");

    label.append(input, checkmark, icon, createSensorCopy(definition));
    input.addEventListener("change", () => {
      const visual = sensorVisuals.get(definition.id);
      if (visual) visual.group.visible = input.checked;
      if (input.checked) selectSensor(definition.id);
      if (!input.checked && selectedSensorId === definition.id) selectSensor(null);
      updateConfigurationSummary();
      updateSensorJson();
    });
    elements.optionalSensors.append(label);
  }
}

function getSensorParts(definition) {
  if (definition.parts) return definition.parts;
  return [{ position: [0, 0, 0], size: definition.size }];
}

function getSensorBeamDirection(definition) {
  return new THREE.Vector3(1, 0, 0);
}

function createLidarSectorGeometry(radius, horizontalFov, verticalFov) {
  const horizontalAngle = THREE.MathUtils.degToRad(Math.min(horizontalFov, 360));
  // A 2D lidar commonly has a zero vertical FOV. Keep that configuration value
  // intact while giving the preview a thin, visible spherical band.
  const verticalAngle = Math.max(
    THREE.MathUtils.degToRad(Math.min(verticalFov, 180)),
    THREE.MathUtils.degToRad(1),
  );
  const horizontalSegments = Math.max(8, Math.min(64, Math.ceil(horizontalAngle / (Math.PI / 18))));
  const verticalSegments = Math.max(2, Math.min(16, Math.ceil(verticalAngle / (Math.PI / 36))));
  const positions = [0, 0, 0];
  const indices = [];

  const vertexIndex = (verticalIndex, horizontalIndex) =>
    1 + verticalIndex * (horizontalSegments + 1) + horizontalIndex;

  for (let verticalIndex = 0; verticalIndex <= verticalSegments; verticalIndex += 1) {
    const vertical =
      -verticalAngle / 2 + (verticalIndex / verticalSegments) * verticalAngle;
    const cosVertical = Math.cos(vertical);
    const sinVertical = Math.sin(vertical);
    for (let horizontalIndex = 0; horizontalIndex <= horizontalSegments; horizontalIndex += 1) {
      const horizontal =
        -horizontalAngle / 2 + (horizontalIndex / horizontalSegments) * horizontalAngle;
      const direction = new THREE.Vector3(
        sinVertical,
        cosVertical * Math.cos(horizontal),
        cosVertical * Math.sin(horizontal),
      );
      positions.push(
        direction.x * radius,
        direction.y * radius,
        direction.z * radius,
      );
    }
  }

  for (let verticalIndex = 0; verticalIndex < verticalSegments; verticalIndex += 1) {
    for (let horizontalIndex = 0; horizontalIndex < horizontalSegments; horizontalIndex += 1) {
      const topLeft = vertexIndex(verticalIndex, horizontalIndex);
      const topRight = vertexIndex(verticalIndex, horizontalIndex + 1);
      const bottomLeft = vertexIndex(verticalIndex + 1, horizontalIndex);
      const bottomRight = vertexIndex(verticalIndex + 1, horizontalIndex + 1);
      indices.push(topLeft, bottomLeft, topRight, topRight, bottomLeft, bottomRight);
    }
  }

  const originIndex = 0;
  for (let horizontalIndex = 0; horizontalIndex < horizontalSegments; horizontalIndex += 1) {
    const bottomLeft = vertexIndex(0, horizontalIndex);
    const bottomRight = vertexIndex(0, horizontalIndex + 1);
    const topLeft = vertexIndex(verticalSegments, horizontalIndex);
    const topRight = vertexIndex(verticalSegments, horizontalIndex + 1);
    indices.push(originIndex, bottomRight, bottomLeft, originIndex, topLeft, topRight);
  }
  for (let verticalIndex = 0; verticalIndex < verticalSegments; verticalIndex += 1) {
    const left = vertexIndex(verticalIndex, 0);
    const leftNext = vertexIndex(verticalIndex + 1, 0);
    const right = vertexIndex(verticalIndex, horizontalSegments);
    const rightNext = vertexIndex(verticalIndex + 1, horizontalSegments);
    indices.push(originIndex, left, leftNext, originIndex, rightNext, right);
  }

  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.Float32BufferAttribute(positions, 3));
  geometry.setIndex(indices);
  geometry.computeVertexNormals();
  return geometry;
}

function getSensorBeamParameters(visual) {
  const type = getSensorConfigurationType(visual.definition);
  if (!type) return null;

  const configuration = visual.configuration;
  const range = type === "camera" ? configuration.farClip : configuration.maxRange;
  const length = THREE.MathUtils.clamp(
    0.1 + (Math.min(Math.max(range, 0), 10) / 10) * 0.2,
    0.1,
    0.3,
  );

  if (type === "range") {
    return {
      direction: getSensorBeamDirection(visual.definition),
      length,
      radius: length * 0.01,
    };
  }

  if (type === "lidar") {
    return {
      direction: getSensorBeamDirection(visual.definition),
      length,
      horizontalFov: configuration.horizontalFov,
      verticalFov: configuration.verticalFov,
    };
  }

  const getFovRadius = (fov) => {
    const fovScale =
      fov >= 359
        ? 1.2
        : Math.tan(THREE.MathUtils.degToRad(Math.min(fov, 170) / 2));
    return THREE.MathUtils.clamp(length * fovScale, length * 0.02, length * 1.2);
  };

  if (type === "radar") {
    return {
      direction: getSensorBeamDirection(visual.definition),
      length,
      horizontalRadius: getFovRadius(configuration.horizontalFov),
      verticalRadius: getFovRadius(configuration.verticalFov),
    };
  }

  const maximumFov = configuration.horizontalFov;

  return {
    direction: getSensorBeamDirection(visual.definition),
    length,
    radius: getFovRadius(maximumFov),
  };
}

function updateSensorBeam(visual) {
  if (!visual.beam) return;

  const parameters = getSensorBeamParameters(visual);
  if (!parameters) return;

  if (visual.beam.mesh) {
    visual.beam.group.remove(visual.beam.mesh, visual.beam.edges);
    visual.beam.mesh.geometry.dispose();
    visual.beam.mesh.material.dispose();
    visual.beam.edges.geometry.dispose();
    visual.beam.edges.material.dispose();
  }

  const isRadar = getSensorConfigurationType(visual.definition) === "radar";
  const isLidar = getSensorConfigurationType(visual.definition) === "lidar";
  const geometry = isLidar
    ? createLidarSectorGeometry(
        parameters.length,
        parameters.horizontalFov,
        parameters.verticalFov,
      )
    : new THREE.ConeGeometry(
        isRadar ? 1 : parameters.radius,
        parameters.length,
        32,
        1,
        true,
      );
  if (isRadar) {
    // ConeGeometry's local X/Z axes become vertical/lateral after the beam
    // is aligned to +X, so preserve the radar's vertical/horizontal FOVs.
    geometry.scale(parameters.verticalRadius, 1, parameters.horizontalRadius);
  }
  if (!isLidar) {
    geometry.rotateX(Math.PI);
    geometry.translate(0, parameters.length / 2, 0);
  }
  const color = new THREE.Color(getSensorColor(visual.definition));
  const material = new THREE.MeshBasicMaterial({
    color,
    transparent: true,
    opacity: 0.16,
    depthWrite: false,
    side: THREE.DoubleSide,
  });
  const mesh = new THREE.Mesh(geometry, material);
  const quaternion = new THREE.Quaternion().setFromUnitVectors(
    new THREE.Vector3(0, 1, 0),
    parameters.direction,
  );
  mesh.quaternion.copy(quaternion);
  mesh.renderOrder = 1;

  const edgeGeometry = new THREE.EdgesGeometry(geometry);
  const edgeMaterial = new THREE.LineBasicMaterial({
    color,
    transparent: true,
    opacity: 0.42,
    depthWrite: false,
  });
  const edges = new THREE.LineSegments(edgeGeometry, edgeMaterial);
  edges.quaternion.copy(quaternion);
  edges.renderOrder = 2;

  visual.beam.group.add(mesh, edges);
  visual.beam.mesh = mesh;
  visual.beam.edges = edges;
}

function createSensorVisual(definition, scene, modelId) {
  const group = new THREE.Group();
  group.name = `${definition.label} sensor`;
  const position = modelId === "dev_drone"
    ? DEV_DRONE_SENSOR_POSITIONS[definition.id]
    : definition.position;
  group.position.fromArray(position);
  group.rotation.fromArray(definition.rotation);
  group.userData.sensorId = definition.id;

  const color = new THREE.Color(getSensorColor(definition));
  const visual = {
    definition,
    group,
    parts: [],
    label: null,
    configuration: createSensorConfiguration(definition, modelId),
    beam: null,
  };

  for (const part of getSensorParts(definition)) {
    const size = [...part.size];
    const geometry = new THREE.BoxGeometry(...size);
    const material = new THREE.MeshStandardMaterial({
      color,
      emissive: color,
      emissiveIntensity: 0.12,
      metalness: 0.15,
      roughness: 0.34,
    });
    const mesh = new THREE.Mesh(geometry, material);
    mesh.position.fromArray(part.position);
    mesh.userData.sensorId = definition.id;
    mesh.castShadow = true;
    mesh.receiveShadow = true;

    const edgeMaterial = new THREE.LineBasicMaterial({
      color: 0xffffff,
      transparent: true,
      opacity: 0.48,
    });
    const edges = new THREE.LineSegments(new THREE.EdgesGeometry(geometry), edgeMaterial);
    edges.position.copy(mesh.position);
    edges.userData.sensorId = definition.id;

    group.add(mesh, edges);
    visual.parts.push({ mesh, edges, edgeMaterial, size });
  }

  if (visual.configuration) {
    const beamGroup = new THREE.Group();
    beamGroup.name = `${definition.label} field of view`;
    visual.beam = { group: beamGroup, mesh: null, edges: null };
    group.add(beamGroup);
    updateSensorBeam(visual);
  }

  const labelElement = createTextElement("span", "sensor-label", definition.label);
  labelElement.style.setProperty("--sensor-color", getSensorColor(definition));
  const label = new CSS2DObject(labelElement);
  const labelOffset = definition.labelOffset || [0, 0, 0];
  label.position.set(
    labelOffset[0],
    visual.parts[0].size[1] / 2 + 0.01 + labelOffset[1],
    labelOffset[2],
  );
  group.add(label);
  visual.label = label;

  group.visible = DEFAULT_SENSOR_IDS.has(definition.id);
  scene.add(group);
  return visual;
}

function getActiveDefinitions() {
  return ALL_SENSORS.filter((definition) => {
    if (DEFAULT_SENSOR_IDS.has(definition.id)) return true;
    return document.querySelector(`#sensor-${definition.id}`)?.checked;
  });
}

function updateConfigurationSummary() {
  const selected = OPTIONAL_SENSORS.filter((definition) =>
    document.querySelector(`#sensor-${definition.id}`)?.checked,
  );
  const activeCount = DEFAULT_SENSORS.length + selected.length;
  elements.sensorCount.textContent = `${activeCount} active`;

  elements.activeSensors.replaceChildren();
  for (const definition of [...DEFAULT_SENSORS, ...selected]) {
    const chip = createTextElement(
      "span",
      `active-chip${selected.includes(definition) ? " optional" : ""}`,
      definition.label,
    );
    chip.style.setProperty("--sensor-color", getSensorColor(definition));
    elements.activeSensors.append(chip);
  }
  updatePreviewLegend([...DEFAULT_SENSORS, ...selected]);
}

function updateSensorHighlight(visual, selected) {
  for (const part of visual.parts) {
    part.mesh.material.emissiveIntensity = selected ? 0.32 : 0.12;
    part.edgeMaterial.opacity = selected ? 0.92 : 0.48;
  }
}

function updateSelectionRows() {
  document.querySelectorAll("[data-sensor-id]").forEach((element) => {
    const isSelected = element.dataset.sensorId === selectedSensorId;
    element.classList.toggle("selected", isSelected);
    if (element.matches("[role=button]")) {
      element.setAttribute("aria-pressed", String(isSelected));
    }
  });
}

function formatNumber(value) {
  const rounded = Number(value.toFixed(6));
  return Object.is(rounded, -0) ? 0 : rounded;
}

function vectorOutput(vector) {
  return {
    x: formatNumber(vector.x),
    y: formatNumber(vector.y),
    z: formatNumber(vector.z),
  };
}

function sizeOutput(visual) {
  const size = visual.parts[0].size;
  const scale = visual.group.scale;
  return {
    x: formatNumber(size[0] * Math.abs(scale.x)),
    y: formatNumber(size[1] * Math.abs(scale.y)),
    z: formatNumber(size[2] * Math.abs(scale.z)),
  };
}

function sensorConfigurationOutput(visual) {
  const type = getSensorConfigurationType(visual.definition);
  const configuration = visual.configuration;
  if (!configuration) return null;

  const updateRate = { update_rate_hz: formatNumber(configuration.updateRate) };
  if (!type) return updateRate;

  if (type === "camera") {
    return {
      type,
      ...updateRate,
      image_format: configuration.imageFormat,
      horizontal_fov_deg: formatNumber(configuration.horizontalFov),
      resolution: {
        width: configuration.resolutionWidth,
        height: configuration.resolutionHeight,
      },
      near_clip_m: formatNumber(configuration.nearClip),
      far_clip_m: formatNumber(configuration.farClip),
    };
  }

  if (type === "lidar") {
    return {
      type,
      ...updateRate,
      horizontal_fov_deg: formatNumber(configuration.horizontalFov),
      vertical_fov_deg: formatNumber(configuration.verticalFov),
      horizontal_samples: configuration.horizontalSamples,
      vertical_samples: configuration.verticalSamples,
      min_range_m: formatNumber(configuration.minRange),
      max_range_m: formatNumber(configuration.maxRange),
      range_resolution_m: formatNumber(configuration.rangeResolution),
    };
  }

  if (type === "range") {
    return {
      type,
      ...updateRate,
      min_range_m: formatNumber(configuration.minRange),
      max_range_m: formatNumber(configuration.maxRange),
      range_resolution_m: formatNumber(configuration.rangeResolution),
    };
  }

  return {
    type,
    ...updateRate,
    min_range_m: formatNumber(configuration.minRange),
    max_range_m: formatNumber(configuration.maxRange),
    horizontal_fov_deg: formatNumber(configuration.horizontalFov),
    vertical_fov_deg: formatNumber(configuration.verticalFov),
    range_resolution_m: formatNumber(configuration.rangeResolution),
    angular_resolution_deg: formatNumber(configuration.angularResolution),
  };
}

function isSensorConfigurationValueValid(visual, field, value) {
  if (!Number.isFinite(value)) return false;
  if (field.min !== undefined && value < field.min) return false;
  if (field.max !== undefined && value > field.max) return false;
  if (field.step === 1 && !Number.isInteger(value)) return false;

  const configuration = visual.configuration;
  if (field.key === "minRange" && value >= configuration.maxRange) return false;
  if (field.key === "maxRange" && value <= configuration.minRange) return false;
  if (field.key === "nearClip" && value >= configuration.farClip) return false;
  if (field.key === "farClip" && value <= configuration.nearClip) return false;
  return true;
}

function updateSensorConfigurationValue(visual, field, input, { commit = false } = {}) {
  if (field.type === "select") {
    visual.configuration[field.key] = input.value;
    updateSensorJson();
    return;
  }

  const value = Number(input.value);
  if (!isSensorConfigurationValueValid(visual, field, value)) {
    if (commit) input.value = visual.configuration[field.key];
    return;
  }

  visual.configuration[field.key] = value;
  updateSensorBeam(visual);
  updateSensorJson();
}

function renderSelectedConfiguration(visual) {
  selectedConfigurationInputs = new Map();
  elements.selectedConfigurationFields.replaceChildren();

  const type = getSensorConfigurationType(visual.definition);
  elements.selectedConfigurationPanel.hidden = false;
  const fields = [
    {
      key: "updateRate",
      label: "Update rate",
      unit: "Hz",
      min: 0,
      step: 0.1,
    },
    ...(type ? SENSOR_CONFIGURATION_FIELDS[type] : []),
  ];

  for (const field of fields) {
    const label = document.createElement("label");
    label.className = "configuration-field";

    const labelText = field.unit ? `${field.label} (${field.unit})` : field.label;
    label.append(createTextElement("span", "configuration-label", labelText));

    const input = document.createElement(field.type === "select" ? "select" : "input");
    input.className = "configuration-input";
    input.dataset.configurationKey = field.key;
    if (field.type === "select") {
      for (const optionValue of field.options) {
        const option = document.createElement("option");
        option.value = optionValue;
        option.textContent = optionValue;
        input.append(option);
      }
    } else {
      input.type = "number";
      if (field.min !== undefined) input.min = field.min;
      if (field.max !== undefined) input.max = field.max;
      if (field.step !== undefined) input.step = field.step;
      input.inputMode = field.step === 1 ? "numeric" : "decimal";
      input.addEventListener("input", () =>
        updateSensorConfigurationValue(visual, field, input),
      );
      input.addEventListener("change", () =>
        updateSensorConfigurationValue(visual, field, input, { commit: true }),
      );
    }
    input.value = visual.configuration[field.key];
    if (field.type === "select") {
      input.addEventListener("change", () => updateSensorConfigurationValue(visual, field, input));
    }

    selectedConfigurationInputs.set(field.key, input);
    label.append(input);
    elements.selectedConfigurationFields.append(label);
  }
}

function buildSensorConfiguration() {
  return {
    model: selectedModel,
    coordinate_frame: "gltf",
    rotation_order: "XYZ",
    rotation_unit: "radians",
    sensors: getActiveDefinitions().map((definition) => {
      const visual = sensorVisuals.get(definition.id);
      const sensor = {
        id: definition.id,
        label: definition.label,
        position: vectorOutput(visual.group.position),
        rotation: vectorOutput(visual.group.rotation),
        size: sizeOutput(visual),
      };
      const configuration = sensorConfigurationOutput(visual);
      if (configuration) sensor.configuration = configuration;
      return sensor;
    }),
  };
}

function updateSensorJson() {
  if (!sensorVisuals.size) return;
  elements.sensorJson.textContent = JSON.stringify(buildSensorConfiguration(), null, 2);
}

function normalizeDegrees(degrees) {
  const normalized = ((degrees + 180) % 360 + 360) % 360 - 180;
  return Object.is(normalized, -0) ? 0 : normalized;
}

function updateRadarOrientationEditor(visual) {
  const isRadar = getSensorConfigurationType(visual?.definition) === "radar";
  elements.radarOrientationPanel.hidden = !isRadar;
  if (!isRadar) return;

  for (const axis of ["y", "z"]) {
    const degrees = normalizeDegrees(THREE.MathUtils.radToDeg(visual.group.rotation[axis]));
    elements.radarOrientationInputs[axis].value = degrees;
    elements.radarOrientationValues[axis].textContent = `${formatNumber(degrees)}°`;
  }
}

function updateRadarOrientation(axis, rawValue) {
  const visual = selectedSensorId ? sensorVisuals.get(selectedSensorId) : null;
  if (!visual || getSensorConfigurationType(visual.definition) !== "radar") return;

  const degrees = Number(rawValue);
  if (!Number.isFinite(degrees)) return;
  visual.group.rotation[axis] = THREE.MathUtils.degToRad(degrees);
  updateRadarOrientationEditor(visual);
  updateSensorJson();
}

function updateSelectedEditor() {
  const visual = selectedSensorId ? sensorVisuals.get(selectedSensorId) : null;
  if (!visual || !visual.group.visible) {
    elements.selectedPanel.hidden = true;
    elements.radarOrientationPanel.hidden = true;
    return;
  }

  elements.selectedPanel.hidden = false;
  elements.selectedTitle.textContent = visual.definition.label;
  elements.selectedKind.textContent = DEFAULT_SENSOR_IDS.has(selectedSensorId)
    ? "Default"
    : "Optional";
  updateRadarOrientationEditor(visual);
  renderSelectedConfiguration(visual);
}

function selectSensor(sensorId) {
  const nextVisual = sensorId ? sensorVisuals.get(sensorId) : null;
  if (nextVisual && !nextVisual.group.visible) return;

  if (selectedSensorId) {
    const previousVisual = sensorVisuals.get(selectedSensorId);
    if (previousVisual) updateSensorHighlight(previousVisual, false);
  }

  selectedSensorId = nextVisual ? sensorId : null;
  if (nextVisual) {
    updateSensorHighlight(nextVisual, true);
    transformControls?.attach(nextVisual.group);
  } else {
    transformControls?.detach();
  }

  updateSelectionRows();
  updateSelectedEditor();
  updateSensorJson();
}

function setTransformMode(mode) {
  transformMode = mode;
  transformControls?.setMode(mode);
  elements.modeButtons.forEach((button) => {
    button.classList.toggle("active", button.dataset.transformMode === mode);
  });
}

async function copySensorJson() {
  const text = elements.sensorJson.textContent;
  try {
    if (navigator.clipboard?.writeText) {
      await navigator.clipboard.writeText(text);
    } else {
      const temporaryInput = document.createElement("textarea");
      temporaryInput.value = text;
      document.body.append(temporaryInput);
      temporaryInput.select();
      document.execCommand("copy");
      temporaryInput.remove();
    }
    const originalLabel = elements.copyJson.textContent;
    elements.copyJson.textContent = "Copied";
    window.setTimeout(() => {
      elements.copyJson.textContent = originalLabel;
    }, 1200);
  } catch (error) {
    console.error("Unable to copy sensor configuration.", error);
    elements.copyJson.textContent = "Copy failed";
    window.setTimeout(() => {
      elements.copyJson.textContent = "Copy JSON";
    }, 1400);
  }
}

function setSdfStatus(message, state) {
  elements.sdfStatus.hidden = !message;
  elements.sdfStatus.dataset.state = state;
  elements.sdfStatus.textContent = message;
}

async function generateSdf() {
  elements.modelSelect.disabled = true;
  elements.generateSdf.disabled = true;
  elements.generateSdf.textContent = "Generating…";
  setSdfStatus("Generating SDF…", "loading");

  try {
    const response = await fetch(sdfGenerationUrl("drone", window.location.search), {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(buildSensorConfiguration()),
    });
    let payload;
    try {
      payload = await response.json();
    } catch {
      payload = {};
    }
    if (!response.ok) {
      throw new Error(payload.error || "The server could not generate the SDF.");
    }
    const generatedPath = typeof payload.absolute_path === "string"
      ? payload.absolute_path
      : "";
    const saved = `Saved to ${payload.path || generatedPath}`;
    setSdfStatus(payload.request_id ? `${saved}. Return to Codex and say “done”.` : saved, "success");
    if (generatedPath && window.opener) {
      window.opener.postMessage({
        type: DRONE_SDF_GENERATED_MESSAGE,
        path: generatedPath,
      }, window.location.origin);
    }
  } catch (error) {
    console.error("Unable to generate drone SDF.", error);
    setSdfStatus(error.message || "Unable to generate the drone SDF.", "error");
  } finally {
    elements.modelSelect.disabled = false;
    elements.generateSdf.disabled = false;
    elements.generateSdf.textContent = "Generate SDF";
  }
}

function handleCanvasPointerDown(event) {
  pointerDownPosition = { x: event.clientX, y: event.clientY };
}

function handleCanvasPointerUp(event) {
  if (!pointerDownPosition || gizmoInteraction || transformControls?.dragging) {
    pointerDownPosition = null;
    return;
  }

  const distance = Math.hypot(
    event.clientX - pointerDownPosition.x,
    event.clientY - pointerDownPosition.y,
  );
  pointerDownPosition = null;
  if (distance > 5) return;

  const bounds = elements.canvas.getBoundingClientRect();
  pointer.x = ((event.clientX - bounds.left) / bounds.width) * 2 - 1;
  pointer.y = -((event.clientY - bounds.top) / bounds.height) * 2 + 1;
  raycaster.setFromCamera(pointer, transformControls.camera);

  const pickableMeshes = [...sensorVisuals.values()]
    .filter((visual) => visual.group.visible)
    .flatMap((visual) => visual.parts.map((part) => part.mesh));
  const hit = raycaster.intersectObjects(pickableMeshes, false)[0];
  selectSensor(hit?.object.userData.sensorId || null);
}

function installInteractionHandlers() {
  elements.modeButtons.forEach((button) => {
    button.addEventListener("click", () => setTransformMode(button.dataset.transformMode));
  });
  elements.viewButtons.forEach((button) => {
    button.addEventListener("click", () => setPreviewCameraView?.(button.dataset.cameraView));
  });
  Object.entries(elements.radarOrientationInputs).forEach(([axis, input]) => {
    input.addEventListener("input", () => updateRadarOrientation(axis, input.value));
  });
  elements.copyJson.addEventListener("click", copySensorJson);
  elements.generateSdf.addEventListener("click", generateSdf);
  elements.canvas.addEventListener("pointerdown", handleCanvasPointerDown);
  elements.canvas.addEventListener("pointerup", handleCanvasPointerUp);
  document.addEventListener("keydown", (event) => {
    if (event.target.matches("input, textarea, select, button")) return;
    if (event.key.toLowerCase() === "w") setTransformMode("translate");
    if (event.key.toLowerCase() === "e") setTransformMode("rotate");
    if (event.key.toLowerCase() === "r") setTransformMode("scale");
  });
}

function createPreview() {
  const scene = new THREE.Scene();

  const camera = new THREE.PerspectiveCamera(35, 1, 0.01, 100);
  camera.position.set(0.8, 0.65, 0.95);

  renderer = new THREE.WebGLRenderer({
    canvas: elements.canvas,
    antialias: true,
    alpha: true,
  });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  renderer.shadowMap.enabled = true;

  const labelRenderer = new CSS2DRenderer();
  labelRenderer.domElement.className = "sensor-label-layer";
  labelRenderer.domElement.setAttribute("aria-hidden", "true");
  elements.previewStage.append(labelRenderer.domElement);

  orbitControls = new OrbitControls(camera, elements.canvas);
  orbitControls.enableDamping = true;
  orbitControls.dampingFactor = 0.07;
  orbitControls.minPolarAngle = 0.25;
  orbitControls.maxPolarAngle = Math.PI - 0.25;
  orbitControls.target.set(0, 0.14, 0);

  transformControls = new TransformControls(camera, elements.canvas);
  transformControls.setSpace("world");
  transformControls.setMode(transformMode);
  scene.add(transformControls.getHelper());
  transformControls.addEventListener("dragging-changed", (event) => {
    orbitControls.enabled = !event.value;
  });
  transformControls.addEventListener("objectChange", () => {
    updateSelectedEditor();
    updateSensorJson();
  });
  transformControls.addEventListener("mouseDown", () => {
    gizmoInteraction = true;
  });
  transformControls.addEventListener("mouseUp", () => {
    window.setTimeout(() => {
      gizmoInteraction = false;
    }, 0);
  });

  const hemisphereLight = new THREE.HemisphereLight(0xe4e4e7, 0x222224, 2.1);
  scene.add(hemisphereLight);

  const keyLight = new THREE.DirectionalLight(0xffffff, 3.1);
  keyLight.position.set(1.5, 2.2, 1.6);
  keyLight.castShadow = true;
  scene.add(keyLight);

  const fillLight = new THREE.DirectionalLight(0xd4d4d8, 1.2);
  fillLight.position.set(-1.6, 0.8, -1.1);
  scene.add(fillLight);

  const grid = new THREE.GridHelper(1.5, 18, 0x4d4d53, 0x303034);
  grid.position.y = -0.003;
  scene.add(grid);

  const modelRoot = new THREE.Group();
  scene.add(modelRoot);

  const modelStates = new Map();
  const loader = new GLTFLoader();
  let modelLoaded = false;
  let cameraAnimation = null;

  function getPreviewBounds() {
    const bounds = new THREE.Box3().setFromObject(modelRoot);
    for (const visual of sensorVisuals.values()) {
      if (visual.group.visible) bounds.union(new THREE.Box3().setFromObject(visual.group));
    }
    return bounds;
  }

  function getCameraFrame() {
    const bounds = getPreviewBounds();
    const size = bounds.getSize(new THREE.Vector3());
    const center = bounds.getCenter(new THREE.Vector3());
    const maxDimension = Math.max(size.x, size.y, size.z, 0.001);
    const distance =
      (maxDimension / (2 * Math.tan(THREE.MathUtils.degToRad(camera.fov / 2)))) * 1.18;
    return { center, distance, maxDimension };
  }

  function setViewButtonsEnabled(enabled) {
    elements.viewButtons.forEach((button) => {
      button.disabled = !enabled;
    });
  }

  function setCameraView(viewId, { animate = true } = {}) {
    const view = CAMERA_VIEWS[viewId];
    if (!modelLoaded || !view) return;

    const frame = getCameraFrame();
    const direction = new THREE.Vector3().fromArray(view.direction).normalize();
    const up = new THREE.Vector3().fromArray(view.up).normalize();
    const distanceScale = viewId === "isometric" ? 1.6 : 1.45;
    const target = frame.center;
    const position = target.clone().add(direction.multiplyScalar(frame.distance * distanceScale));

    setActiveCameraView(viewId);
    if (!animate) {
      cameraAnimation = null;
      orbitControls.enabled = true;
      camera.position.copy(position);
      camera.up.copy(up);
      camera.lookAt(target);
      orbitControls.target.copy(target);
      orbitControls.minDistance = frame.maxDimension * 0.7;
      orbitControls.maxDistance = frame.maxDimension * 9;
      orbitControls.update();
      return;
    }

    orbitControls.enabled = false;
    cameraAnimation = {
      startedAt: performance.now(),
      duration: 350,
      fromPosition: camera.position.clone(),
      toPosition: position,
      fromUp: camera.up.clone(),
      toUp: up,
      fromTarget: orbitControls.target.clone(),
      toTarget: target.clone(),
      frame,
    };
  }

  function updateCameraAnimation() {
    if (!cameraAnimation) return;

    const animation = cameraAnimation;
    const elapsed = performance.now() - animation.startedAt;
    const linearProgress = Math.min(1, elapsed / animation.duration);
    const progress = 1 - (1 - linearProgress) ** 3;
    camera.position.lerpVectors(animation.fromPosition, animation.toPosition, progress);
    camera.up.lerpVectors(animation.fromUp, animation.toUp, progress);
    const target = animation.fromTarget.clone().lerp(animation.toTarget, progress);
    camera.lookAt(target);

    if (linearProgress >= 1) {
      camera.position.copy(animation.toPosition);
      camera.up.copy(animation.toUp);
      camera.lookAt(animation.toTarget);
      orbitControls.target.copy(animation.toTarget);
      orbitControls.minDistance = animation.frame.maxDimension * 0.7;
      orbitControls.maxDistance = animation.frame.maxDimension * 9;
      orbitControls.enabled = true;
      orbitControls.update();
      cameraAnimation = null;
    }
  }

  setPreviewCameraView = setCameraView;
  setViewButtonsEnabled(false);
  orbitControls.addEventListener("start", () => {
    if (!cameraAnimation) setActiveCameraView(null);
  });

  function resize() {
    const bounds = elements.previewStage.getBoundingClientRect();
    const width = Math.max(1, bounds.width);
    const height = Math.max(1, bounds.height);
    renderer.setSize(width, height, false);
    labelRenderer.setSize(width, height);
    camera.aspect = width / height;
    camera.updateProjectionMatrix();
  }

  function showModel(model) {
    modelRoot.add(model);
    modelLoaded = true;
    setViewButtonsEnabled(true);
    setCameraView("isometric", { animate: false });
    elements.loadingOverlay.hidden = true;
    setPreviewStatus("Model ready", "ready");
  }

  function switchModel(modelId) {
    const profile = DRONE_MODELS[modelId];
    selectSensor(null);
    const previous = modelStates.get(selectedModel);
    if (previous) previous.sensors.visible = false;
    selectedModel = modelId;

    let state = modelStates.get(modelId);
    if (!state) {
      const sensors = new THREE.Group();
      scene.add(sensors);
      const visuals = new Map(ALL_SENSORS.map((definition) =>
        [definition.id, createSensorVisual(definition, sensors, modelId)],
      ));
      state = { sensors, visuals, model: null, loading: false };
      modelStates.set(modelId, state);
    }
    state.sensors.visible = true;
    sensorVisuals = state.visuals;
    for (const definition of OPTIONAL_SENSORS) {
      document.getElementById(`sensor-${definition.id}`).checked =
        sensorVisuals.get(definition.id).group.visible;
    }

    elements.previewTitle.textContent = `${profile.label} sensor layout`;
    elements.canvas.setAttribute("aria-label", `Interactive 3D preview of ${profile.label}`);
    elements.previewError.hidden = true;
    setSdfStatus("", "");
    updateConfigurationSummary();
    updateSensorJson();

    modelRoot.clear();
    modelLoaded = false;
    cameraAnimation = null;
    orbitControls.enabled = true;
    setActiveCameraView(null);
    setViewButtonsEnabled(false);
    if (state.model) {
      showModel(state.model);
      return;
    }

    elements.loadingLabel.textContent = `Loading ${profile.label} model…`;
    elements.loadingOverlay.hidden = false;
    setPreviewStatus("Loading model", "loading");
    if (state.loading) return;

    state.loading = true;
    loader.load(
      profile.url,
      (gltf) => {
        gltf.scene.traverse((object) => {
          if (!object.isMesh) return;
          object.castShadow = true;
          object.receiveShadow = true;
        });
        state.model = gltf.scene;
        state.loading = false;
        if (selectedModel === modelId) showModel(state.model);
      },
      (event) => {
        if (selectedModel !== modelId || !event.total) return;
        const percent = Math.round((event.loaded / event.total) * 100);
        elements.loadingLabel.textContent = `Loading ${profile.label} model… ${percent}%`;
      },
      (error) => {
        state.loading = false;
        if (selectedModel !== modelId) return;
        console.error(`Unable to load the ${profile.label} model.`, error);
        elements.loadingOverlay.hidden = true;
        elements.previewErrorDetail.textContent = `Unable to load ${profile.url}.`;
        elements.previewError.hidden = false;
        setPreviewStatus("Model unavailable", "error");
      },
    );
  }

  installInteractionHandlers();
  switchModel(elements.modelSelect.value);
  elements.modelSelect.addEventListener("change", () => switchModel(elements.modelSelect.value));
  elements.modelSelect.disabled = false;
  elements.copyJson.disabled = false;
  elements.generateSdf.disabled = false;
  resize();
  window.addEventListener("resize", resize);

  function render() {
    requestAnimationFrame(render);
    updateCameraAnimation();
    if (!cameraAnimation) orbitControls.update();
    renderer.render(scene, camera);
    labelRenderer.render(scene, camera);
  }
  render();
}

function showPreviewError(error) {
  console.error("Unable to initialize the 3D preview.", error);
  elements.loadingOverlay.hidden = true;
  elements.previewError.hidden = false;
  setPreviewStatus("Preview unavailable", "error");
}

renderDefaultSensorList();
renderOptionalSensorList();
updateConfigurationSummary();

try {
  createPreview();
} catch (error) {
  showPreviewError(error);
}
