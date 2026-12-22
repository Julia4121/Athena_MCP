import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { TransformControls } from "three/addons/controls/TransformControls.js";
import { ColladaLoader } from "three/addons/loaders/ColladaLoader.js";
import { ENVIRONMENT_SDF_GENERATED_MESSAGE, sdfGenerationUrl } from "../shared/sdf_handoff.mjs";

const ENVIRONMENTS = {
  basement: {
    label: "Basement",
    description: "Long, narrow textured room",
    length: 30,
    width: 2.5,
    height: 3.5,
    texture: "/models/environments/basement_wall/basement_wall.jpg",
    textureLabel: "basement_wall.jpg",
  },
  tripleA: {
    label: "TripleA",
    description: "Large open testing room",
    length: 34,
    width: 15.5,
    height: 10.8,
    texture: "/models/environments/brick_box_3x1x3/materials/textures/simple_box.png",
    textureLabel: "simple_box.png",
  },
};

const OBJECT_DEFINITIONS = {
  cardboard_box: { label: "Cardboard box", icon: "□", footprint: { x: 0.6, z: 0.5 } },
  table: { label: "Table", icon: "┳", footprint: { x: 1.7, z: 1.0 } },
  chair: { label: "Office chair", icon: "♧", footprint: { x: 1.0, z: 1.0 } },
};

const WALL_THICKNESS = 0.5;
const PILLAR_CLEARANCE = 0.001;
const PLACEMENT_FEEDBACK_DURATION_MS = 2500;
const FLOOR_TEXTURE_URL = "/models/environments/floor/floor_texture.jpg";
const CARD_URL = "/models/environments/cardboard_box/materials/textures/cardboard_box.png";
const TABLE_URL = "/models/environments/Table/Table_Diffuse.jpg";
const CHAIR_MESH_URL = "/models/environments/Office%20Chair/meshes/officechair.dae";
const CHAIR_ALBEDO_URL = "/models/environments/Office%20Chair/materials/textures/OfficeChair_Albedo.png";

const elements = {
  environmentOptions: document.querySelector("#environment-options"),
  environmentStatus: document.querySelector("#environment-status"),
  environmentStatusLabel: document.querySelector("#environment-status-label"),
  roomDetails: document.querySelector("#room-details"),
  showCeiling: document.querySelector("#show-ceiling"),
  pillarFields: document.querySelector("#pillar-fields"),
  pillarFeedback: document.querySelector("#pillar-feedback"),
  pillarCount: document.querySelector("#pillar-count"),
  placementInputs: [...document.querySelectorAll('input[name="pillar-placement"]')],
  randomizePillars: document.querySelector("#randomize-pillars"),
  pillarList: document.querySelector("#pillar-list"),
  objectCount: document.querySelector("#object-count"),
  objectList: document.querySelector("#object-list"),
  canvas: document.querySelector("#preview-canvas"),
  previewStage: document.querySelector("#preview-stage"),
  loadingOverlay: document.querySelector("#loading-overlay"),
  previewError: document.querySelector("#preview-error"),
  placementFeedback: document.querySelector("#placement-feedback"),
  placementFeedbackTitle: document.querySelector("#placement-feedback-title"),
  placementFeedbackMessage: document.querySelector("#placement-feedback-message"),
  modeButtons: [...document.querySelectorAll("[data-transform-mode]")],
  viewButtons: [...document.querySelectorAll("[data-camera-view]")],
  selectionLabel: document.querySelector("#selection-label"),
  deleteSelected: document.querySelector("#delete-selected"),
  environmentJson: document.querySelector("#environment-json"),
  generateSdf: document.querySelector("#generate-sdf"),
  sdfStatus: document.querySelector("#sdf-status"),
};

function clone(value) {
  return JSON.parse(JSON.stringify(value));
}

function createConfig() {
  return {
    pillars: {
      shape: "circular",
      radius_m: 0.2,
      length_m: 0.4,
      width_m: 0.4,
      count: 0,
      placement: "manual",
      positions: [],
    },
    objects: [],
  };
}

const state = {
  currentEnvironment: "basement",
  configs: { basement: createConfig(), tripleA: createConfig() },
  scene: null,
  camera: null,
  renderer: null,
  orbitControls: null,
  transformControls: null,
  roomGroup: null,
  grid: null,
  selectedKey: null,
  transformMode: "translate",
  entityGroups: new Map(),
  textureLoader: new THREE.TextureLoader(),
  colladaLoader: new ColladaLoader(),
  chairPromise: null,
  pointerDown: null,
  dragStart: null,
  placementFeedbackTimeout: null,
};

function currentEnvironment() {
  return ENVIRONMENTS[state.currentEnvironment];
}

function currentConfig() {
  return state.configs[state.currentEnvironment];
}

function setStatus(message, status = "ready") {
  elements.environmentStatus.dataset.state = status;
  elements.environmentStatusLabel.textContent = message;
}

function clearPillarFeedback() {
  elements.pillarFeedback.hidden = true;
  elements.pillarFeedback.textContent = "";
}

function showPillarFeedback(message) {
  elements.pillarFeedback.textContent = message;
  elements.pillarFeedback.hidden = false;
}

function hidePlacementFeedback() {
  if (state.placementFeedbackTimeout !== null) {
    window.clearTimeout(state.placementFeedbackTimeout);
    state.placementFeedbackTimeout = null;
  }
  elements.placementFeedback.hidden = true;
}

function showPlacementFeedback(message) {
  elements.placementFeedbackTitle.textContent = "Placement rejected";
  elements.placementFeedbackMessage.textContent = message;
  elements.placementFeedback.hidden = false;
  if (state.placementFeedbackTimeout !== null) window.clearTimeout(state.placementFeedbackTimeout);
  state.placementFeedbackTimeout = window.setTimeout(() => {
    state.placementFeedbackTimeout = null;
    elements.placementFeedback.hidden = true;
  }, PLACEMENT_FEEDBACK_DURATION_MS);
}

function setSdfStatus(message, status = "") {
  elements.sdfStatus.hidden = !message;
  elements.sdfStatus.dataset.state = status;
  elements.sdfStatus.textContent = message;
}

function createRoomMaterial(textureUrl, opacity) {
  const texture = state.textureLoader.load(textureUrl);
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.wrapS = THREE.RepeatWrapping;
  texture.wrapT = THREE.RepeatWrapping;
  texture.repeat.set(4, 2);
  return new THREE.MeshStandardMaterial({
    map: texture,
    color: 0xffffff,
    roughness: 0.88,
    transparent: opacity < 1,
    opacity,
    side: THREE.DoubleSide,
  });
}

function addRoomPart(group, name, size, position, material, visible = true) {
  const mesh = new THREE.Mesh(new THREE.BoxGeometry(...size), material);
  mesh.name = name;
  mesh.position.set(...position);
  mesh.receiveShadow = true;
  mesh.userData.roomPart = true;
  mesh.visible = visible;
  group.add(mesh);
  return mesh;
}

function addRoomPlane(group, name, size, position, rotationX, material, visible = true) {
  const mesh = new THREE.Mesh(new THREE.PlaneGeometry(...size), material);
  mesh.name = name;
  mesh.position.set(...position);
  mesh.rotation.x = rotationX;
  mesh.receiveShadow = true;
  mesh.userData.roomPart = true;
  mesh.visible = visible;
  group.add(mesh);
  return mesh;
}

function createRoomGroup() {
  const environment = currentEnvironment();
  const group = new THREE.Group();
  group.name = `${environment.label} room`;
  const wallMaterial = createRoomMaterial(environment.texture, 0.62);
  const floorMaterial = createRoomMaterial(FLOOR_TEXTURE_URL, 0.82);
  const ceilingMaterial = createRoomMaterial(environment.texture, 0.2);
  const wall = WALL_THICKNESS;

  addRoomPlane(
    group,
    "floor",
    [environment.length + wall * 2, environment.width + wall * 2],
    [0, 0, 0],
    -Math.PI / 2,
    floorMaterial,
  );
  const ceiling = addRoomPlane(
    group,
    "ceiling",
    [environment.length + wall * 2, environment.width + wall * 2],
    [0, environment.height, 0],
    Math.PI / 2,
    ceilingMaterial,
    elements.showCeiling.checked,
  );
  ceiling.userData.ceiling = true;
  addRoomPart(group, "left wall", [wall, environment.height, environment.width], [-environment.length / 2 - wall / 2, environment.height / 2, 0], wallMaterial);
  addRoomPart(group, "right wall", [wall, environment.height, environment.width], [environment.length / 2 + wall / 2, environment.height / 2, 0], wallMaterial);
  addRoomPart(group, "front wall", [environment.length + wall * 2, environment.height, wall], [0, environment.height / 2, -environment.width / 2 - wall / 2], wallMaterial);
  addRoomPart(group, "back wall", [environment.length + wall * 2, environment.height, wall], [0, environment.height / 2, environment.width / 2 + wall / 2], wallMaterial);
  return group;
}

function pillarFootprint(config = currentConfig().pillars) {
  if (config.shape === "circular") {
    const radius = Number(config.radius_m);
    return { x: radius, z: radius, circle: true };
  }
  return {
    x: Number(config.length_m) / 2,
    z: Number(config.width_m) / 2,
    circle: false,
  };
}

function rotatedHalfExtents(width, depth, yaw = 0) {
  const halfWidth = width / 2;
  const halfDepth = depth / 2;
  const cosine = Math.abs(Math.cos(yaw));
  const sine = Math.abs(Math.sin(yaw));
  return {
    x: cosine * halfWidth + sine * halfDepth,
    z: sine * halfWidth + cosine * halfDepth,
  };
}

function pillarEntity(x, z, config = currentConfig().pillars) {
  const footprint = pillarFootprint(config);
  return footprint.circle
    ? { x, z, circle: true, radius: footprint.x }
    : { x, z, circle: false, halfX: footprint.x, halfZ: footprint.z };
}

function furnitureEntity(object, x = Number(object.x), z = Number(object.z), yaw = Number(object.yaw) || 0) {
  const footprint = OBJECT_DEFINITIONS[object.type]?.footprint;
  if (!footprint) return null;
  const halfExtents = rotatedHalfExtents(footprint.x, footprint.z, yaw);
  return { id: object.id, x, z, circle: false, halfX: halfExtents.x, halfZ: halfExtents.z };
}

function entityFitsRoom(entity) {
  const environment = currentEnvironment();
  const halfX = entity.circle ? entity.radius : entity.halfX;
  const halfZ = entity.circle ? entity.radius : entity.halfZ;
  return [entity.x, entity.z, halfX, halfZ].every(Number.isFinite)
    && Math.abs(entity.x) + halfX <= environment.length / 2 + 1e-8
    && Math.abs(entity.z) + halfZ <= environment.width / 2 + 1e-8;
}

function circleBoxOverlap(circle, box) {
  const closestX = THREE.MathUtils.clamp(circle.x, box.x - box.halfX, box.x + box.halfX);
  const closestZ = THREE.MathUtils.clamp(circle.z, box.z - box.halfZ, box.z + box.halfZ);
  return Math.hypot(circle.x - closestX, circle.z - closestZ) < circle.radius + PILLAR_CLEARANCE;
}

function entitiesOverlap(first, second) {
  if (first.circle && second.circle) {
    return Math.hypot(first.x - second.x, first.z - second.z)
      < first.radius + second.radius + PILLAR_CLEARANCE;
  }
  if (first.circle) return circleBoxOverlap(first, second);
  if (second.circle) return circleBoxOverlap(second, first);
  return Math.abs(first.x - second.x) < first.halfX + second.halfX + PILLAR_CLEARANCE
    && Math.abs(first.z - second.z) < first.halfZ + second.halfZ + PILLAR_CLEARANCE;
}

function isPillarPositionValid(
  index,
  x,
  z,
  positions = currentConfig().pillars.positions,
  pillarConfig = currentConfig().pillars,
  objects = currentConfig().objects,
) {
  const candidate = pillarEntity(x, z, pillarConfig);
  if (!entityFitsRoom(candidate)) return false;

  for (let otherIndex = 0; otherIndex < positions.length; otherIndex += 1) {
    if (otherIndex === index) continue;
    const other = positions[otherIndex];
    if (!other) continue;
    if (entitiesOverlap(candidate, pillarEntity(Number(other.x), Number(other.y), pillarConfig))) return false;
  }
  for (const object of objects) {
    const other = furnitureEntity(object);
    if (other && entitiesOverlap(candidate, other)) return false;
  }
  return true;
}

function isObjectPositionValid(
  objectOrId,
  x,
  z,
  yaw,
  objects = currentConfig().objects,
  pillarConfig = currentConfig().pillars,
) {
  const object = typeof objectOrId === "object"
    ? objectOrId
    : objects.find((item) => item.id === objectOrId);
  if (!object) return false;
  const candidate = furnitureEntity(object, x, z, yaw);
  if (!candidate || !entityFitsRoom(candidate)) return false;
  for (const position of pillarConfig.positions) {
    if (entitiesOverlap(candidate, pillarEntity(Number(position.x), Number(position.y), pillarConfig))) return false;
  }
  for (const other of objects) {
    if (other.id === object.id) continue;
    const otherEntity = furnitureEntity(other);
    if (otherEntity && entitiesOverlap(candidate, otherEntity)) return false;
  }
  return true;
}

function candidateGrid(count, pillarConfig = currentConfig().pillars) {
  const environment = currentEnvironment();
  const footprint = pillarFootprint(pillarConfig);
  const minX = -environment.length / 2 + footprint.x;
  const maxX = environment.length / 2 - footprint.x;
  const minZ = -environment.width / 2 + footprint.z;
  const maxZ = environment.width / 2 - footprint.z;
  const stepX = footprint.x * 2 + PILLAR_CLEARANCE;
  const stepZ = footprint.z * 2 + PILLAR_CLEARANCE;
  const candidates = [];
  for (let z = minZ; z <= maxZ + 1e-8; z += stepZ) {
    for (let x = minX; x <= maxX + 1e-8; x += stepX) {
      candidates.push({ x, y: z });
    }
  }
  return candidates.slice(0, Math.max(count, candidates.length));
}

function reconcilePillarPositions(nextPositions, count, pillarConfig = currentConfig().pillars) {
  const accepted = [];
  for (const position of nextPositions.slice(0, count)) {
    const candidate = { x: Number(position.x), y: Number(position.y) };
    if (isPillarPositionValid(accepted.length, candidate.x, candidate.y, accepted, pillarConfig)) accepted.push(candidate);
  }
  const candidates = candidateGrid(count, pillarConfig);
  for (const candidate of candidates) {
    if (accepted.length >= count) break;
    if (isPillarPositionValid(accepted.length, candidate.x, candidate.y, accepted, pillarConfig)) accepted.push(candidate);
  }
  return accepted.length === count ? accepted : null;
}

function randomPillarLayout(count) {
  const environment = currentEnvironment();
  const footprint = pillarFootprint();
  const minX = -environment.length / 2 + footprint.x;
  const maxX = environment.length / 2 - footprint.x;
  const minZ = -environment.width / 2 + footprint.z;
  const maxZ = environment.width / 2 - footprint.z;
  const positions = [];
  for (let index = 0; index < count; index += 1) {
    let placed = null;
    for (let attempt = 0; attempt < 20000; attempt += 1) {
      const candidate = {
        x: minX + Math.random() * Math.max(0, maxX - minX),
        y: minZ + Math.random() * Math.max(0, maxZ - minZ),
      };
      if (isPillarPositionValid(index, candidate.x, candidate.y, positions)) {
        placed = candidate;
        break;
      }
    }
    if (!placed) return null;
    positions.push(placed);
  }
  return positions;
}

function createPillarVisual(index) {
  const config = currentConfig().pillars;
  const environment = currentEnvironment();
  const group = new THREE.Group();
  group.name = `Pillar ${index + 1}`;
  group.userData.entityKey = `pillar:${index}`;
  group.userData.entityType = "pillar";
  const footprint = pillarFootprint(config);
  const geometry = footprint.circle
    ? new THREE.CylinderGeometry(footprint.x, footprint.x, environment.height, 32)
    : new THREE.BoxGeometry(footprint.x * 2, environment.height, footprint.z * 2);
  const material = new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.7 });
  const mesh = new THREE.Mesh(geometry, material);
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  mesh.userData.entityKey = group.userData.entityKey;
  group.add(mesh);
  const position = config.positions[index];
  group.position.set(position.x, environment.height / 2, position.y);
  state.entityGroups.set(group.userData.entityKey, group);
  return group;
}

function createTexturedMaterial(url, color = 0xffffff) {
  const texture = state.textureLoader.load(url);
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.wrapS = THREE.RepeatWrapping;
  texture.wrapT = THREE.RepeatWrapping;
  return new THREE.MeshStandardMaterial({ map: texture, color, roughness: 0.82 });
}

function createCardboardVisual() {
  const mesh = new THREE.Mesh(
    new THREE.BoxGeometry(0.5, 0.3, 0.4),
    createTexturedMaterial(CARD_URL),
  );
  mesh.position.y = 0.15;
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  return mesh;
}

function createTableVisual() {
  const group = new THREE.Group();
  const top = new THREE.Mesh(new THREE.BoxGeometry(1.5, 0.03, 0.8), createTexturedMaterial(TABLE_URL));
  top.position.y = 1;
  top.castShadow = true;
  top.receiveShadow = true;
  group.add(top);
  const legMaterial = new THREE.MeshStandardMaterial({ color: 0x969da7, roughness: 0.72 });
  for (const x of [-0.68, 0.68]) {
    for (const z of [-0.38, 0.38]) {
      const leg = new THREE.Mesh(new THREE.CylinderGeometry(0.02, 0.02, 1, 12), legMaterial);
      leg.position.set(x, 0.5, z);
      leg.castShadow = true;
      group.add(leg);
    }
  }
  return group;
}

function prepareChairScene(scene) {
  const albedo = state.textureLoader.load(CHAIR_ALBEDO_URL);
  // ColladaLoader already applies the DAE's <unit meter="0.010000" />
  // declaration. Preserve that native scale so the preview matches the
  // Office Chair SDF, which does not apply an additional mesh scale.
  scene.updateMatrixWorld(true);
  albedo.colorSpace = THREE.SRGBColorSpace;
  const bounds = new THREE.Box3().setFromObject(scene);
  const center = bounds.getCenter(new THREE.Vector3());
  scene.position.x -= center.x;
  scene.position.y -= bounds.min.y;
  scene.position.z -= center.z;
  scene.traverse((object) => {
    if (!object.isMesh) return;
    object.castShadow = true;
    object.receiveShadow = true;
    object.material = new THREE.MeshStandardMaterial({ map: albedo, color: 0xffffff, roughness: 0.68, metalness: 0.05 });
  });
  return scene;
}

function loadChairScene() {
  if (!state.chairPromise) {
    state.chairPromise = new Promise((resolve, reject) => {
      state.colladaLoader.load(CHAIR_MESH_URL, (collada) => resolve(prepareChairScene(collada.scene)), undefined, reject);
    });
  }
  return state.chairPromise;
}

function createObjectVisual(object) {
  const group = new THREE.Group();
  group.name = OBJECT_DEFINITIONS[object.type].label;
  group.userData.entityKey = `object:${object.id}`;
  group.userData.entityType = "object";
  group.position.set(object.x, 0, object.z);
  group.rotation.y = object.yaw;
  if (object.type === "cardboard_box") group.add(createCardboardVisual());
  if (object.type === "table") group.add(createTableVisual());
  if (object.type === "chair") {
    const placeholder = new THREE.Mesh(new THREE.BoxGeometry(0.5, 1, 0.5), new THREE.MeshStandardMaterial({ color: 0x8e9db4, transparent: true, opacity: 0.5 }));
    placeholder.position.y = 0.5;
    group.add(placeholder);
    loadChairScene().then((scene) => {
      const liveGroup = state.entityGroups.get(group.userData.entityKey);
      if (!liveGroup || !liveGroup.parent) return;
      liveGroup.remove(placeholder);
      const chair = scene.clone(true);
      liveGroup.add(chair);
      chair.traverse((object3d) => {
        if (object3d.isMesh) object3d.userData.entityKey = group.userData.entityKey;
      });
    }).catch(() => setStatus("Chair preview unavailable", "error"));
  }
  group.traverse((object3d) => {
    if (object3d.isMesh) {
      object3d.castShadow = true;
      object3d.receiveShadow = true;
      object3d.userData.entityKey = group.userData.entityKey;
    }
  });
  state.entityGroups.set(group.userData.entityKey, group);
  return group;
}

function clearSelection() {
  state.selectedKey = null;
  state.transformControls.detach();
  elements.selectionLabel.textContent = "Nothing selected";
  elements.deleteSelected.disabled = true;
  renderEntityLists();
}

function updateHighlight(group, active) {
  group.traverse((object) => {
    if (!object.isMesh || !object.material) return;
    const materials = Array.isArray(object.material) ? object.material : [object.material];
    for (const material of materials) {
      if (!material.emissive) continue;
      material.emissive.set(active ? 0x577a63 : 0x000000);
      material.emissiveIntensity = active ? 0.55 : 0;
    }
  });
}

function selectEntity(key) {
  if (state.selectedKey === key) return;
  if (state.selectedKey) {
    const previous = state.entityGroups.get(state.selectedKey);
    if (previous) updateHighlight(previous, false);
  }
  state.selectedKey = key;
  const group = state.entityGroups.get(key);
  if (!group) {
    clearSelection();
    return;
  }
  updateHighlight(group, true);
  const isPillar = group.userData.entityType === "pillar";
  if (isPillar && state.transformMode === "rotate") setTransformMode("translate");
  const canTransform = !isPillar || currentConfig().pillars.placement === "manual";
  if (canTransform) state.transformControls.attach(group);
  else state.transformControls.detach();
  const label = isPillar ? group.name : `${group.name} · hand placed`;
  elements.selectionLabel.textContent = canTransform ? label : `${label} · choose Hand place to drag`;
  elements.deleteSelected.disabled = false;
  renderEntityLists();
}

function updatePillarFromTransform(group) {
  const index = Number(group.userData.entityKey.split(":")[1]);
  const config = currentConfig().pillars;
  const position = { x: group.position.x, y: group.position.z };
  if (!isPillarPositionValid(index, position.x, position.y)) {
    if (state.dragStart) group.position.set(state.dragStart.x, currentEnvironment().height / 2, state.dragStart.z);
    showPlacementFeedback("Pillar must stay inside the room and cannot overlap another pillar or furniture.");
    setStatus("Layout restored", "ready");
    return;
  }
  config.positions[index] = position;
  state.dragStart = { x: group.position.x, z: group.position.z, yaw: group.rotation.y };
  hidePlacementFeedback();
  setStatus("Layout updated", "ready");
}

function updateObjectFromTransform(group) {
  const id = group.userData.entityKey.slice("object:".length);
  const object = currentConfig().objects.find((item) => item.id === id);
  if (!object) return;
  const x = group.position.x;
  const z = group.position.z;
  const yaw = group.rotation.y;
  if (!isObjectPositionValid(object, x, z, yaw)) {
    if (state.dragStart) {
      group.position.set(state.dragStart.x, 0, state.dragStart.z);
      group.rotation.y = state.dragStart.yaw;
    }
    showPlacementFeedback("Furniture must stay inside the room and cannot overlap a pillar or another object.");
    setStatus("Layout restored", "ready");
    return;
  }
  object.x = x;
  object.z = z;
  object.yaw = yaw;
  state.dragStart = { x, z, yaw };
  hidePlacementFeedback();
}

function updateFromTransform() {
  const group = state.selectedKey ? state.entityGroups.get(state.selectedKey) : null;
  if (!group) return;
  if (group.userData.entityType === "pillar") updatePillarFromTransform(group);
  else updateObjectFromTransform(group);
  renderEntityLists();
  updateManifestOutput();
}

function setTransformMode(mode) {
  const selected = state.selectedKey ? state.entityGroups.get(state.selectedKey) : null;
  if (mode === "rotate" && selected?.userData.entityType === "pillar") mode = "translate";
  state.transformMode = mode;
  state.transformControls.setMode(mode);
  state.transformControls.showX = mode === "translate";
  state.transformControls.showZ = mode === "translate";
  state.transformControls.showY = mode === "rotate";
  elements.modeButtons.forEach((button) => button.classList.toggle("active", button.dataset.transformMode === mode));
}

function removeSelected() {
  if (!state.selectedKey) return;
  const [kind, id] = state.selectedKey.split(":");
  if (kind === "pillar") {
    const next = clone(currentConfig().pillars);
    next.positions.splice(Number(id), 1);
    next.count -= 1;
    currentConfig().pillars = next;
  } else if (kind === "object") {
    currentConfig().objects = currentConfig().objects.filter((object) => object.id !== id);
  }
  clearSelection();
  rebuildScene();
  renderControls();
}

function renderEnvironmentOptions() {
  elements.environmentOptions.replaceChildren();
  for (const [id, environment] of Object.entries(ENVIRONMENTS)) {
    const button = document.createElement("button");
    button.type = "button";
    button.className = `environment-option${id === state.currentEnvironment ? " active" : ""}`;
    button.dataset.environment = id;
    button.setAttribute("role", "radio");
    button.setAttribute("aria-checked", String(id === state.currentEnvironment));
    button.innerHTML = `<strong>${environment.label}</strong><span class="option-check" aria-hidden="true">${id === state.currentEnvironment ? "✓" : ""}</span><small>${environment.description} · ${environment.length} × ${environment.width} × ${environment.height} m</small>`;
    button.addEventListener("click", () => switchEnvironment(id));
    elements.environmentOptions.append(button);
  }
}

function renderRoomDetails() {
  const environment = currentEnvironment();
  elements.roomDetails.innerHTML = [
    ["Length", environment.length],
    ["Width", environment.width],
    ["Height", environment.height],
  ].map(([label, value]) => `<div class="room-stat"><span>${label}</span><strong>${value.toFixed(2)}</strong></div>`).join("");
}

function createField(label, input) {
  const wrapper = document.createElement("label");
  wrapper.className = "configuration-field";
  const text = document.createElement("span");
  text.textContent = label;
  wrapper.append(text, input);
  return wrapper;
}

function numericInput(id, value, step = "0.01", min = "0.01") {
  const input = document.createElement("input");
  input.className = "configuration-input";
  input.id = id;
  input.type = "number";
  input.min = min;
  input.step = step;
  input.value = value;
  return input;
}

function renderPillarFields() {
  const pillars = currentConfig().pillars;
  const environment = currentEnvironment();
  elements.pillarFields.replaceChildren();
  const shape = document.createElement("select");
  shape.className = "configuration-input";
  shape.innerHTML = '<option value="circular">Circular</option><option value="square">Square</option>';
  shape.value = pillars.shape;
  shape.addEventListener("change", () => {
    const next = clone(pillars);
    next.shape = shape.value;
    commitPillarConfig(next);
  });
  elements.pillarFields.append(createField("Pillar shape", shape));

  if (pillars.shape === "circular") {
    const radius = numericInput("pillar-radius", pillars.radius_m);
    radius.addEventListener("change", () => {
      const next = clone(pillars);
      next.radius_m = Number(radius.value);
      commitPillarConfig(next);
    });
    elements.pillarFields.append(createField("Radius", radius));
  } else {
    const length = numericInput("pillar-length", pillars.length_m);
    const width = numericInput("pillar-width", pillars.width_m);
    length.addEventListener("change", () => {
      const next = clone(pillars);
      next.length_m = Number(length.value);
      commitPillarConfig(next);
    });
    width.addEventListener("change", () => {
      const next = clone(pillars);
      next.width_m = Number(width.value);
      commitPillarConfig(next);
    });
    elements.pillarFields.append(createField("Length", length), createField("Width", width));
  }

  const height = numericInput("pillar-height", environment.height, "0.01", "0.01");
  height.readOnly = true;
  elements.pillarFields.append(createField("Height (room height)", height));
  const count = numericInput("pillar-number", pillars.count, "1", "0");
  count.addEventListener("change", () => {
    const next = clone(pillars);
    next.count = Math.max(0, Math.floor(Number(count.value)));
    commitPillarConfig(next);
  });
  elements.pillarFields.append(createField("Number of pillars", count));
}

function renderPillarList() {
  const pillars = currentConfig().pillars;
  elements.pillarCount.textContent = `${pillars.count} placed`;
  elements.pillarList.replaceChildren();
  pillars.positions.forEach((position, index) => {
    const button = document.createElement("button");
    button.type = "button";
    button.className = `entity-row${state.selectedKey === `pillar:${index}` ? " active" : ""}`;
    button.innerHTML = `<strong>Pillar ${index + 1}</strong><small>${position.x.toFixed(2)}, ${position.y.toFixed(2)}</small>`;
    button.addEventListener("click", () => selectEntity(`pillar:${index}`));
    elements.pillarList.append(button);
  });
}

function renderObjectList() {
  const objects = currentConfig().objects;
  elements.objectCount.textContent = `${objects.length} added`;
  elements.objectList.replaceChildren();
  for (const object of objects) {
    const button = document.createElement("button");
    button.type = "button";
    button.className = `entity-row${state.selectedKey === `object:${object.id}` ? " active" : ""}`;
    button.innerHTML = `<strong>${OBJECT_DEFINITIONS[object.type].label}</strong><small>${object.x.toFixed(2)}, ${object.z.toFixed(2)}</small>`;
    button.addEventListener("click", () => selectEntity(`object:${object.id}`));
    elements.objectList.append(button);
  }
}

function renderEntityLists() {
  renderPillarList();
  renderObjectList();
}

function renderControls() {
  renderEnvironmentOptions();
  renderRoomDetails();
  renderPillarFields();
  elements.placementInputs.forEach((input) => {
    input.checked = input.value === currentConfig().pillars.placement;
  });
  elements.randomizePillars.disabled = currentConfig().pillars.count === 0;
  renderEntityLists();
  updateManifestOutput();
}

function commitPillarConfig(next) {
  const previous = clone(currentConfig().pillars);
  if (!Number.isFinite(next.count) || next.count < 0) {
    showPillarFeedback("Pillar count must be valid.");
    setStatus("Layout unchanged", "ready");
    return;
  }
  const dimensions = next.shape === "circular"
    ? [Number(next.radius_m)]
    : [Number(next.length_m), Number(next.width_m)];
  if (!dimensions.every((value) => Number.isFinite(value) && value > 0)) {
    currentConfig().pillars = previous;
    showPillarFeedback("Pillar dimensions must be greater than zero.");
    setStatus("Layout unchanged", "ready");
    renderPillarFields();
    return;
  }
  const geometryChanged = next.shape !== previous.shape
    || Number(next.radius_m) !== Number(previous.radius_m)
    || Number(next.length_m) !== Number(previous.length_m)
    || Number(next.width_m) !== Number(previous.width_m);
  const nextPositions = next.positions || [];
  if (geometryChanged && nextPositions.length === next.count) {
    const existingLayoutFits = nextPositions.every((position, index) => (
      isPillarPositionValid(
        index,
        Number(position.x),
        Number(position.y),
        nextPositions,
        next,
      )
    ));
    if (!existingLayoutFits) {
      currentConfig().pillars = previous;
      showPillarFeedback("Pillar changes would overlap furniture or leave the room.");
      setStatus("Layout unchanged", "ready");
      renderPillarFields();
      return;
    }
  }
  const positions = reconcilePillarPositions(nextPositions, next.count, next);
  if (!positions) {
    currentConfig().pillars = previous;
    showPillarFeedback("That pillar layout cannot fit without overlap.");
    setStatus("Layout unchanged", "ready");
    renderPillarFields();
    return;
  }
  next.positions = positions;
  currentConfig().pillars = next;
  clearPillarFeedback();
  setStatus("Layout updated", "ready");
  rebuildScene();
  renderControls();
}

function switchEnvironment(id) {
  if (!ENVIRONMENTS[id] || id === state.currentEnvironment) return;
  clearSelection();
  clearPillarFeedback();
  state.currentEnvironment = id;
  state.grid?.removeFromParent();
  state.grid = createGrid();
  state.scene.add(state.grid);
  rebuildScene();
  renderControls();
  fitCamera();
}

function randomizePillars() {
  const pillars = currentConfig().pillars;
  const positions = randomPillarLayout(pillars.count);
  if (!positions) {
    showPillarFeedback("Not enough room for non-overlapping pillars.");
    setStatus("Layout unchanged", "ready");
    return;
  }
  pillars.positions = positions;
  pillars.placement = "random";
  clearPillarFeedback();
  setStatus("Pillars randomized", "ready");
  rebuildScene();
  renderControls();
}

function addObject(type) {
  const objects = currentConfig().objects;
  const index = objects.length;
  const object = { id: `${type}-${Date.now()}-${index}`, type, x: 0, z: 0, yaw: 0 };
  const placement = findObjectPlacement(object);
  if (!placement) {
    setStatus("Not enough room for non-overlapping furniture", "error");
    return;
  }
  object.x = placement.x;
  object.z = placement.z;
  objects.push(object);
  rebuildScene();
  renderControls();
  selectEntity(`object:${object.id}`);
}

function findObjectPlacement(object) {
  const environment = currentEnvironment();
  const footprint = OBJECT_DEFINITIONS[object.type]?.footprint;
  if (!footprint) return null;
  const halfExtents = rotatedHalfExtents(footprint.x, footprint.z, object.yaw);
  const minX = -environment.length / 2 + halfExtents.x;
  const maxX = environment.length / 2 - halfExtents.x;
  const minZ = -environment.width / 2 + halfExtents.z;
  const maxZ = environment.width / 2 - halfExtents.z;
  const preferred = {
    x: THREE.MathUtils.clamp((currentConfig().objects.length % 4 - 1.5) * 1.2, minX, maxX),
    z: THREE.MathUtils.clamp((Math.floor(currentConfig().objects.length / 4) % 3 - 1) * 1.1, minZ, maxZ),
  };
  const candidates = [preferred];
  for (let z = minZ; z <= maxZ + 1e-8; z += 0.5) {
    for (let x = minX; x <= maxX + 1e-8; x += 0.5) candidates.push({ x, z });
  }
  return candidates.find((candidate) => isObjectPositionValid(object, candidate.x, candidate.z, object.yaw)) || null;
}

function rebuildScene() {
  if (state.roomGroup) state.scene.remove(state.roomGroup);
  for (const group of state.entityGroups.values()) state.scene.remove(group);
  state.entityGroups.clear();
  state.roomGroup = createRoomGroup();
  state.scene.add(state.roomGroup);
  const config = currentConfig();
  config.pillars.positions.forEach((_, index) => state.scene.add(createPillarVisual(index)));
  config.objects.forEach((object) => state.scene.add(createObjectVisual(object)));
  if (state.selectedKey) {
    const selectedKey = state.selectedKey;
    state.selectedKey = null;
    const selected = state.entityGroups.get(selectedKey);
    if (selected) selectEntity(selectedKey);
    else clearSelection();
  }
  updateManifestOutput();
}

function createGrid() {
  const size = Math.max(currentEnvironment().length, currentEnvironment().width);
  const grid = new THREE.GridHelper(size, Math.max(10, Math.round(size)), 0x4d4d53, 0x303034);
  grid.position.y = 0.002;
  grid.material.transparent = true;
  grid.material.opacity = 0.32;
  return grid;
}

function buildManifest() {
  const config = currentConfig();
  const pillars = {
    shape: config.pillars.shape,
    radius_m: Number(config.pillars.radius_m),
    length_m: Number(config.pillars.length_m),
    width_m: Number(config.pillars.width_m),
    count: config.pillars.count,
    placement: config.pillars.placement,
    positions: config.pillars.positions.map((position, index) => ({
      id: `pillar-${index + 1}`,
      position: { x: position.x, y: position.y },
      yaw: 0,
    })),
  };
  return {
    environment: state.currentEnvironment,
    pillars,
    objects: config.objects.map((object) => ({
      id: object.id,
      type: object.type,
      position: { x: object.x, y: object.z },
      yaw: object.yaw,
    })),
  };
}

function updateManifestOutput() {
  elements.environmentJson.textContent = JSON.stringify(buildManifest(), null, 2);
}

function fitCamera() {
  const environment = currentEnvironment();
  const center = new THREE.Vector3(0, environment.height / 2, 0);
  const maxDimension = Math.max(environment.length + WALL_THICKNESS, environment.width + WALL_THICKNESS, environment.height, 1);
  const distance = maxDimension / (2 * Math.tan(THREE.MathUtils.degToRad(state.camera.fov / 2))) * 1.12;
  state.camera.near = Math.max(0.05, maxDimension / 1000);
  state.camera.far = maxDimension * 8;
  state.camera.updateProjectionMatrix();
  state.camera.position.set(distance * 0.9, distance * 0.62, distance * 1.05);
  state.camera.lookAt(center);
  state.orbitControls.target.copy(center);
  state.orbitControls.minDistance = maxDimension * 0.25;
  state.orbitControls.maxDistance = maxDimension * 8;
  state.orbitControls.update();
}

function setCameraView(view) {
  const environment = currentEnvironment();
  const target = new THREE.Vector3(0, environment.height / 2, 0);
  const maxDimension = Math.max(environment.length, environment.width, environment.height, 1);
  const distance = maxDimension * (view === "top" ? 1.25 : 1.05);
  const direction = {
    top: new THREE.Vector3(0, 1, 0),
    front: new THREE.Vector3(0, 0.22, 1).normalize(),
    isometric: new THREE.Vector3(0.9, 0.62, 1).normalize(),
  }[view];
  state.camera.position.copy(target).add(direction.multiplyScalar(distance));
  state.camera.up.set(0, 1, 0);
  if (view === "top") state.camera.up.set(0, 0, -1);
  state.camera.lookAt(target);
  state.orbitControls.target.copy(target);
  state.orbitControls.update();
  elements.viewButtons.forEach((button) => button.classList.toggle("active", button.dataset.cameraView === view));
}

function handleCanvasPointerDown(event) {
  hidePlacementFeedback();
  state.pointerDown = { x: event.clientX, y: event.clientY };
  const group = state.selectedKey ? state.entityGroups.get(state.selectedKey) : null;
  if (group) state.dragStart = { x: group.position.x, z: group.position.z, yaw: group.rotation.y };
}

function handleCanvasPointerUp(event) {
  if (!state.pointerDown || state.transformControls.dragging) {
    state.pointerDown = null;
    return;
  }
  const distance = Math.hypot(event.clientX - state.pointerDown.x, event.clientY - state.pointerDown.y);
  state.pointerDown = null;
  if (distance > 5) return;
  const bounds = elements.canvas.getBoundingClientRect();
  const pointer = new THREE.Vector2(
    ((event.clientX - bounds.left) / bounds.width) * 2 - 1,
    -((event.clientY - bounds.top) / bounds.height) * 2 + 1,
  );
  const raycaster = new THREE.Raycaster();
  raycaster.setFromCamera(pointer, state.camera);
  const hits = raycaster.intersectObjects(state.scene.children, true);
  const hit = hits.find((intersection) => intersection.object.userData.entityKey);
  selectEntity(hit?.object.userData.entityKey || null);
}

function installControls() {
  elements.showCeiling.addEventListener("change", () => {
    const ceiling = state.roomGroup?.getObjectByName("ceiling");
    if (ceiling) ceiling.visible = elements.showCeiling.checked;
  });
  elements.placementInputs.forEach((input) => input.addEventListener("change", () => {
    currentConfig().pillars.placement = input.value;
    renderControls();
    if (state.selectedKey?.startsWith("pillar:")) {
      const selectedKey = state.selectedKey;
      state.selectedKey = null;
      selectEntity(selectedKey);
    }
  }));
  elements.randomizePillars.addEventListener("click", randomizePillars);
  document.querySelectorAll(".object-add").forEach((button) => button.addEventListener("click", () => addObject(button.dataset.objectType)));
  elements.modeButtons.forEach((button) => button.addEventListener("click", () => setTransformMode(button.dataset.transformMode)));
  elements.viewButtons.forEach((button) => button.addEventListener("click", () => setCameraView(button.dataset.cameraView)));
  elements.generateSdf.addEventListener("click", generateSdf);
  elements.deleteSelected.addEventListener("click", removeSelected);
  elements.canvas.addEventListener("pointerdown", handleCanvasPointerDown);
  elements.canvas.addEventListener("pointerup", handleCanvasPointerUp);
  state.transformControls.addEventListener("dragging-changed", (event) => {
    state.orbitControls.enabled = !event.value;
    if (!event.value) updateFromTransform();
  });
  state.transformControls.addEventListener("mouseDown", () => {
    hidePlacementFeedback();
    const group = state.selectedKey ? state.entityGroups.get(state.selectedKey) : null;
    if (group) state.dragStart = { x: group.position.x, z: group.position.z, yaw: group.rotation.y };
  });
  state.transformControls.addEventListener("objectChange", updateFromTransform);
  document.addEventListener("keydown", (event) => {
    if (event.target.matches("input, select, button")) return;
    if (event.key.toLowerCase() === "w") setTransformMode("translate");
    if (event.key.toLowerCase() === "e") setTransformMode("rotate");
    if (event.key === "Delete" || event.key === "Backspace") removeSelected();
  });
}

async function generateSdf() {
  elements.generateSdf.disabled = true;
  elements.generateSdf.textContent = "Generating…";
  setSdfStatus("Generating environment.sdf…", "loading");
  try {
    const response = await fetch(sdfGenerationUrl("environment", window.location.search), {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(buildManifest()),
    });
    let payload = {};
    try { payload = await response.json(); } catch { /* The status below is actionable without a response body. */ }
    if (!response.ok) throw new Error(payload.error || "The server could not generate the environment SDF.");
    const saved = `Saved to ${payload.path || "models/environments/environment.sdf"}`;
    setSdfStatus(payload.request_id ? `${saved}. Return to Codex and say “done”.` : saved, "success");
    if (typeof payload.absolute_path === "string" && window.opener) {
      window.opener.postMessage({
        type: ENVIRONMENT_SDF_GENERATED_MESSAGE,
        path: payload.absolute_path,
      }, window.location.origin);
    }
  } catch (error) {
    console.error("Unable to generate environment SDF.", error);
    setSdfStatus(error.message || "Unable to generate the environment SDF.", "error");
  } finally {
    elements.generateSdf.disabled = false;
    elements.generateSdf.textContent = "Generate environment.sdf";
  }
}

function createPreview() {
  state.scene = new THREE.Scene();
  state.camera = new THREE.PerspectiveCamera(38, 1, 0.05, 200);
  state.renderer = new THREE.WebGLRenderer({ canvas: elements.canvas, antialias: true, alpha: true });
  state.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  state.renderer.outputColorSpace = THREE.SRGBColorSpace;
  state.renderer.shadowMap.enabled = true;
  state.renderer.shadowMap.type = THREE.PCFSoftShadowMap;

  state.orbitControls = new OrbitControls(state.camera, elements.canvas);
  state.orbitControls.enableDamping = true;
  state.orbitControls.dampingFactor = 0.07;
  state.orbitControls.minPolarAngle = 0.15;
  state.orbitControls.maxPolarAngle = Math.PI - 0.15;
  state.transformControls = new TransformControls(state.camera, elements.canvas);
  state.transformControls.setSpace("world");
  state.scene.add(state.transformControls.getHelper());
  setTransformMode("translate");

  state.scene.add(new THREE.HemisphereLight(0xe4e4e7, 0x222224, 2.2));
  const keyLight = new THREE.DirectionalLight(0xffffff, 3.2);
  keyLight.position.set(8, 14, 9);
  keyLight.castShadow = true;
  state.scene.add(keyLight);
  const fillLight = new THREE.DirectionalLight(0xd4d4d8, 1.2);
  fillLight.position.set(-10, 6, -8);
  state.scene.add(fillLight);
  state.grid = createGrid();
  state.scene.add(state.grid);
  installControls();
  rebuildScene();
  renderControls();
  setCameraView("isometric");
  elements.loadingOverlay.hidden = true;

  function resize() {
    const bounds = elements.previewStage.getBoundingClientRect();
    const width = Math.max(1, bounds.width);
    const height = Math.max(1, bounds.height);
    state.renderer.setSize(width, height, false);
    state.camera.aspect = width / height;
    state.camera.updateProjectionMatrix();
  }
  resize();
  window.addEventListener("resize", resize);
  function render() {
    requestAnimationFrame(render);
    state.orbitControls.update();
    state.renderer.render(state.scene, state.camera);
  }
  render();
}

try {
  createPreview();
} catch (error) {
  console.error("Unable to initialize the environment preview.", error);
  elements.loadingOverlay.hidden = true;
  elements.previewError.hidden = false;
  setStatus("Preview unavailable", "error");
}
