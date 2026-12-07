/**
 * @file app.js
 * @brief Three.js 场景主循环、交互控制、.glb 模型加载、EmberProbe 遥测轮询与 Webview postMessage 对接。
 */

import * as THREE from "three";
import { OrbitControls } from "./vendor/controls/OrbitControls.js";
import { GLTFLoader } from "./vendor/loaders/GLTFLoader.js";
import {
  SwerveSimulatorCore,
  WHEEL_META,
  DEG_PER_RAD,
  CHASSIS_NORMAL_LINEAR_MAX_RPM,
  CHASSIS_NORMAL_WZ_MAX_RPM,
  CHASSIS_SMALL_GYRO_LINEAR_MAX_RPM,
  CHASSIS_SMALL_GYRO_WZ_RPM,
  CHASSIS_DRIVE_MAX_RPM,
} from "./swerve_kinematics.js";
import {
  buildBuiltinSwerveRobot,
  bindCustomGlbModel,
  createWheelVectorsOverlay,
  updateRobotVisuals,
} from "./robot_model.js";
import { buildRoboMasterArena } from "./arena.js";
import { ArenaCollider } from "./collision.js";

const container = document.getElementById("canvas-container");
const labelsLayer = document.getElementById("labels-layer");
const viewportWrap = document.getElementById("viewport-wrap");
const dropMask = document.getElementById("drop-mask");

// --- Three.js 场景初始化（明亮清晰的 RM 室内赛场光环境） ---
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x283548);
scene.fog = new THREE.FogExp2(0x283548, 0.015);

const camera = new THREE.PerspectiveCamera(44, container.clientWidth / container.clientHeight, 0.02, 80);
camera.position.set(0.95, 0.65, 0.85);

const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.setSize(container.clientWidth, container.clientHeight);
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.24;
container.appendChild(renderer.domElement);

const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
controls.target.set(0.03, 0.14, 0);

// 赛场高亮度多点照明（确保地面标线、墙体与碳板车体均清晰通透）
scene.add(new THREE.HemisphereLight(0xf8fafc, 0x475569, 1.45));
const keyLight = new THREE.DirectionalLight(0xffffff, 1.85);
keyLight.position.set(5.2, 9.5, 4.8);
keyLight.castShadow = true;
keyLight.shadow.mapSize.set(2048, 2048);
keyLight.shadow.camera.left = -8.5;
keyLight.shadow.camera.right = 8.5;
keyLight.shadow.camera.top = 8.5;
keyLight.shadow.camera.bottom = -8.5;
keyLight.shadow.camera.near = 1;
keyLight.shadow.camera.far = 25;
keyLight.shadow.bias = -0.0004;
scene.add(keyLight);

const rimLight = new THREE.DirectionalLight(0xdbeafe, 0.95);
rimLight.position.set(-5.0, 5.5, -4.5);
scene.add(rimLight);

// 远景外围底板（托住赛场外围，避免底部漏空）
const outerGround = new THREE.Mesh(
  new THREE.PlaneGeometry(50, 50),
  new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.92, metalness: 0.05 })
);
outerGround.rotation.x = -Math.PI * 0.5;
outerGround.position.y = -0.045;
scene.add(outerGround);

// 清晰 1m 赛场叠加参考网格 + 世界坐标轴
const majorGrid = new THREE.GridHelper(14, 14, 0xcbd5e1, 0x94a3b8);
majorGrid.position.y = 0.0025;
majorGrid.material.transparent = true;
majorGrid.material.opacity = 0.22;
scene.add(majorGrid);

// 精准赛场容器与碰撞器（支持 RMUL2027 3V3 / RMUL2027 1V1 / RM 标准环氧场地实时切换）
const arenaContainer = new THREE.Group();
arenaContainer.name = "arena_container";
scene.add(arenaContainer);
const arenaCache = new Map();
const arenaColliderCache = new Map();
const arenaLoader = new GLTFLoader();
let activeCollider = new ArenaCollider(0.265);

const ARENA_BOUNDS = {
  rmul_3v3: { minX: -6.0, maxX: 6.0, minZ: -4.0, maxZ: 4.0 },
  rmul_1v1: { minX: -2.55, maxX: 2.55, minZ: -2.55, maxZ: 2.55 },
  procedural: { minX: -6.95, maxX: 6.95, minZ: -4.95, maxZ: 4.95 },
};

// 各场地红蓝双方精确起始点（RM 坐标系 worldX, worldY 与朝向 yawDeg）
const SPAWN_POINTS = {
  rmul_3v3: {
    red: { worldX: 4.76, worldY: -2.99, yawDeg: 150 },
    blue: { worldX: -4.76, worldY: 2.99, yawDeg: -30 },
  },
  rmul_1v1: {
    red: { worldX: 2.0, worldY: -2.0, yawDeg: 135 },
    blue: { worldX: -2.0, worldY: 2.0, yawDeg: -45 },
  },
  procedural: {
    red: { worldX: -5.5, worldY: 0.0, yawDeg: 0 },
    blue: { worldX: 5.5, worldY: 0.0, yawDeg: 180 },
  },
};

function activateArenaObject(preset, rootObj) {
  arenaContainer.clear();
  arenaContainer.add(rootObj);
  majorGrid.visible = preset !== "procedural";
  if (!arenaColliderCache.has(preset)) {
    const collider = new ArenaCollider(0.265);
    collider.buildFromObject(rootObj, ARENA_BOUNDS[preset] || null);
    arenaColliderCache.set(preset, collider);
  }
  activeCollider = arenaColliderCache.get(preset);
}

function loadArenaPreset(preset, moveToSpawn = true) {
  if (arenaCache.has(preset)) {
    activateArenaObject(preset, arenaCache.get(preset));
    if (moveToSpawn) teleportToSpawn(preset, ui.team);
    return;
  }
  if (preset === "procedural") {
    const proc = buildRoboMasterArena(renderer);
    arenaCache.set(preset, proc);
    activateArenaObject(preset, proc);
    if (moveToSpawn) teleportToSpawn(preset, ui.team);
    return;
  }
  const url = preset === "rmul_1v1" ? "./arenas/rmul2027_1v1.glb" : "./arenas/rmul2027_3v3.glb";
  arenaLoader.load(
    url,
    (gltf) => {
      const root = gltf.scene;
      root.traverse((obj) => {
        if (obj.isMesh) {
          obj.receiveShadow = true;
          obj.castShadow = true;
        }
      });
      arenaCache.set(preset, root);
      if (document.getElementById("arena-select").value === preset) {
        activateArenaObject(preset, root);
        if (moveToSpawn) teleportToSpawn(preset, ui.team);
      }
    },
    undefined,
    () => {
      loadArenaPreset("procedural", moveToSpawn);
    }
  );
}

// 3D 立体地面轨迹带（带宽度与微凸脊高度，从俯视到低角度追尾均清晰可见，且保持车体正常深度遮挡）
const MAX_TRAIL = 320;
const TRAIL_HALF_W = 0.0055;
const TRAIL_BASE_Y = 0.003;
const TRAIL_RIDGE_Y = 0.0075;
const trailPoints = [];
const trailVerts = new Float32Array((MAX_TRAIL - 1) * 12 * 3); // 每段 4 个三角形（左右两斜坡），共 12 顶点
const trailGeo = new THREE.BufferGeometry();
trailGeo.setAttribute("position", new THREE.BufferAttribute(trailVerts, 3));
trailGeo.setDrawRange(0, 0);
const trailMesh = new THREE.Mesh(
  trailGeo,
  new THREE.MeshBasicMaterial({
    color: 0x38bdf8,
    side: THREE.DoubleSide,
    transparent: true,
    opacity: 0.68,
    depthTest: true,
    depthWrite: false,
    fog: false,
  })
);
trailMesh.frustumCulled = false;
scene.add(trailMesh);

function rebuildTrailRibbon() {
  const segCount = Math.max(0, trailPoints.length - 1);
  if (segCount === 0) {
    trailGeo.setDrawRange(0, 0);
    return;
  }
  let ptr = 0;
  const pushTri = (ax, ay, az, bx, by, bz, cx, cy, cz) => {
    trailVerts[ptr++] = ax; trailVerts[ptr++] = ay; trailVerts[ptr++] = az;
    trailVerts[ptr++] = bx; trailVerts[ptr++] = by; trailVerts[ptr++] = bz;
    trailVerts[ptr++] = cx; trailVerts[ptr++] = cy; trailVerts[ptr++] = cz;
  };
  for (let i = 0; i < segCount; i++) {
    const p0 = trailPoints[i];
    const p1 = trailPoints[i + 1];
    const dx = p1.x - p0.x;
    const dz = p1.z - p0.z;
    const len = Math.hypot(dx, dz) || 1;
    const nx = (-dz / len) * TRAIL_HALF_W;
    const nz = (dx / len) * TRAIL_HALF_W;

    const l0x = p0.x + nx, l0z = p0.z + nz;
    const r0x = p0.x - nx, r0z = p0.z - nz;
    const l1x = p1.x + nx, l1z = p1.z + nz;
    const r1x = p1.x - nx, r1z = p1.z - nz;

    // 左侧斜坡（左边缘 -> 中心高脊）
    pushTri(l0x, TRAIL_BASE_Y, l0z, p0.x, TRAIL_RIDGE_Y, p0.z, l1x, TRAIL_BASE_Y, l1z);
    pushTri(p0.x, TRAIL_RIDGE_Y, p0.z, p1.x, TRAIL_RIDGE_Y, p1.z, l1x, TRAIL_BASE_Y, l1z);
    // 右侧斜坡（中心高脊 -> 右边缘）
    pushTri(p0.x, TRAIL_RIDGE_Y, p0.z, r0x, TRAIL_BASE_Y, r0z, p1.x, TRAIL_RIDGE_Y, p1.z);
    pushTri(r0x, TRAIL_BASE_Y, r0z, r1x, TRAIL_BASE_Y, r1z, p1.x, TRAIL_RIDGE_Y, p1.z);
  }
  trailGeo.attributes.position.needsUpdate = true;
  trailGeo.setDrawRange(0, segCount * 12);
}

// --- 核心状态与模型 ---
const simCore = new SwerveSimulatorCore();
const vectorOverlay = createWheelVectorsOverlay();
scene.add(vectorOverlay.group);

const builtinModel = buildBuiltinSwerveRobot();
let customModel = null;
let activeModel = builtinModel;
scene.add(activeModel.root);

// 轮位悬浮标签与状态表行
const wheelLabels = [];
const tbody = document.getElementById("telemetry-tbody");
const tableRows = [];

for (const meta of WHEEL_META) {
  const lbl = document.createElement("div");
  lbl.className = "wheel-label";
  labelsLayer.appendChild(lbl);
  wheelLabels.push(lbl);

  const tr = document.createElement("tr");
  tr.innerHTML = `
    <td>${meta.label}(${meta.motorId})</td>
    <td class="c-tgt">0.0°</td>
    <td class="c-cur">0.0°</td>
    <td class="c-enc">${meta.zeroEnc}</td>
    <td class="c-err">0.0°/1.00</td>
    <td class="c-rpm">0/0</td>
    <td class="c-dir badge-fwd">FWD</td>
  `;
  tbody.appendChild(tr);
  tableRows.push({
    tgt: tr.querySelector(".c-tgt"),
    cur: tr.querySelector(".c-cur"),
    enc: tr.querySelector(".c-enc"),
    err: tr.querySelector(".c-err"),
    rpm: tr.querySelector(".c-rpm"),
    dir: tr.querySelector(".c-dir"),
  });
}

// --- UI 控件引用 ---
const ui = {
  sourceMode: "virtual", // "virtual" | "probe"
  chassisMode: "normal", // "normal" | "gyro" | "stop" | "follow" | "mouse-gyro"
  team: "blue",          // "blue" | "red"
  followChassis: false,
  probePolling: false,
  probeTimer: null,
  lastWebviewSnap: null,
  aimYawRad: 0.0,
  aimPitchRad: 0.0,
  mouseDragging: false,
  prevGroundMoveBeforeMouseMode: false,
  wasMouseMode: false,
  lastHitWall: false,
};

function isMouseAimMode(mode = ui.chassisMode) {
  return ui.sourceMode === "virtual" && (mode === "follow" || mode === "mouse-gyro");
}

function wrapRadPi(rad) {
  return Math.atan2(Math.sin(rad), Math.cos(rad));
}

const sliderVx = document.getElementById("slider-vx");
const sliderVy = document.getElementById("slider-vy");
const sliderWz = document.getElementById("slider-wz");
const valVx = document.getElementById("val-vx");
const valVy = document.getElementById("val-vy");
const valWz = document.getElementById("val-wz");
const sliderResp = document.getElementById("slider-resp");
const valResp = document.getElementById("val-resp");
const sliderDriveScale = document.getElementById("slider-drive-scale");
const valDriveScale = document.getElementById("val-drive-scale");

const chkMinorArc = document.getElementById("chk-minor-arc");
const chkCosScale = document.getElementById("chk-cos-scale");
const chkGroundMove = document.getElementById("chk-ground-move");
const chkWorldCentric = document.getElementById("chk-world-centric");
const chkFallbackKin = document.getElementById("chk-fallback-kin");

const glbScaleSel = document.getElementById("glb-scale");
const glbSteerAxisSel = document.getElementById("glb-steer-axis");
const glbWheelAxisSel = document.getElementById("glb-wheel-axis");
const glbBindStatus = document.getElementById("glb-bind-status");
const probeStatusBox = document.getElementById("probe-status");
const btnProbeToggle = document.getElementById("btn-probe-toggle");
const inputYawZero = document.getElementById("input-yaw-zero");
const chkYawInvert = document.getElementById("chk-yaw-invert");

// 恢复上次保存的云台零点标定
const savedYawZero = localStorage.getItem("rm_sim_yaw_zero");
if (savedYawZero !== null && Number.isFinite(Number(savedYawZero))) {
  inputYawZero.value = savedYawZero;
}
chkYawInvert.checked = localStorage.getItem("rm_sim_yaw_invert") === "1";

function saveYawZero(deg) {
  const wrapped = ((Number(deg) % 360) + 360) % 360;
  inputYawZero.value = wrapped.toFixed(1);
  localStorage.setItem("rm_sim_yaw_zero", inputYawZero.value);
}
inputYawZero.addEventListener("change", () => saveYawZero(Number(inputYawZero.value) || 0));
chkYawInvert.addEventListener("change", () => localStorage.setItem("rm_sim_yaw_invert", chkYawInvert.checked ? "1" : "0"));
document.getElementById("btn-yaw-set-front").addEventListener("click", () => saveYawZero(simCore.gimbalYawDeg));
document.getElementById("btn-yaw-flip180").addEventListener("click", () => saveYawZero((Number(inputYawZero.value) || 0) + 180));

function syncSlidersDisplay() {
  valVx.textContent = `${sliderVx.value} RPM`;
  valVy.textContent = `${sliderVy.value} RPM`;
  valWz.textContent = `${sliderWz.value} RPM`;
}
[sliderVx, sliderVy, sliderWz].forEach((el) => el.addEventListener("input", syncSlidersDisplay));

sliderResp.addEventListener("input", () => {
  valResp.textContent = `${Number(sliderResp.value).toFixed(2)}x`;
});
sliderDriveScale.addEventListener("input", () => {
  valDriveScale.textContent = `${Number(sliderDriveScale.value).toFixed(1)}x`;
});

// 模式按钮切换
const mouseModeHint = document.getElementById("mouse-mode-hint");
const crosshairEl = document.getElementById("crosshair");

function setChassisMode(mode) {
  const enteringMouse = (mode === "follow" || mode === "mouse-gyro") && ui.sourceMode === "virtual";
  const leavingMouse = ui.wasMouseMode && !enteringMouse;

  ui.chassisMode = mode;
  document.getElementById("mode-normal").classList.toggle("active", mode === "normal");
  document.getElementById("mode-gyro").classList.toggle("active", mode === "gyro");
  document.getElementById("mode-stop").classList.toggle("active", mode === "stop");
  document.getElementById("mode-follow").classList.toggle("active", mode === "follow");
  document.getElementById("mode-mouse-gyro").classList.toggle("active", mode === "mouse-gyro");
  mouseModeHint.classList.toggle("hidden", !enteringMouse);

  if (enteringMouse) {
    if (!ui.wasMouseMode) {
      ui.prevGroundMoveBeforeMouseMode = chkGroundMove.checked;
      ui.aimYawRad = simCore.worldYawRad;
      ui.aimPitchRad = 0.0;
    }
    ui.wasMouseMode = true;
    chkGroundMove.checked = true;
    controls.enabled = false;
    sliderWz.disabled = true;
    sliderWz.value = mode === "mouse-gyro" ? String(CHASSIS_SMALL_GYRO_WZ_RPM) : "0";
  } else {
    if (leavingMouse) {
      ui.wasMouseMode = false;
      ui.mouseDragging = false;
      if (document.pointerLockElement === renderer.domElement) {
        document.exitPointerLock();
      }
      crosshairEl.classList.remove("visible");
      controls.enabled = true;
      chkGroundMove.checked = ui.prevGroundMoveBeforeMouseMode;
      // 退出鼠标云台模式：清零自转速度并恢复原本底盘坐标系视角
      sliderWz.value = "0";
      setCameraPreset(ui.followChassis ? "follow" : "iso");
    }
    if (mode === "gyro") {
      sliderWz.value = String(CHASSIS_SMALL_GYRO_WZ_RPM);
      sliderWz.disabled = true;
    } else {
      sliderWz.disabled = false;
      if (mode === "stop") {
        sliderVx.value = "0";
        sliderVy.value = "0";
        sliderWz.value = "0";
      }
    }
  }
  syncSlidersDisplay();
}
document.getElementById("mode-normal").addEventListener("click", () => setChassisMode("normal"));
document.getElementById("mode-gyro").addEventListener("click", () => setChassisMode("gyro"));
document.getElementById("mode-stop").addEventListener("click", () => setChassisMode("stop"));
document.getElementById("mode-follow").addEventListener("click", () => setChassisMode("follow"));
document.getElementById("mode-mouse-gyro").addEventListener("click", () => setChassisMode("mouse-gyro"));

// 鼠标视角控制枪管转向（支持点击锁定指针 + 左键拖拽双方式）
const MOUSE_YAW_SENS = 0.0038;
const MOUSE_PITCH_SENS = 0.0028;
const MAX_PITCH_RAD = (32 * Math.PI) / 180;
const MIN_PITCH_RAD = (-22 * Math.PI) / 180;

renderer.domElement.addEventListener("mousedown", (e) => {
  if (!isMouseAimMode()) return;
  if (e.button === 0) {
    ui.mouseDragging = true;
    if (document.pointerLockElement !== renderer.domElement && renderer.domElement.requestPointerLock) {
      try {
        renderer.domElement.requestPointerLock();
      } catch (_err) {
        // 某些嵌入环境不支持 PointerLock，自动回退为左键拖拽转向
      }
    }
  }
});
window.addEventListener("mouseup", () => { ui.mouseDragging = false; });
window.addEventListener("mousemove", (e) => {
  if (!isMouseAimMode()) return;
  const locked = document.pointerLockElement === renderer.domElement;
  if (!locked && !ui.mouseDragging) return;
  ui.aimYawRad = wrapRadPi(ui.aimYawRad - e.movementX * MOUSE_YAW_SENS);
  ui.aimPitchRad = Math.max(MIN_PITCH_RAD, Math.min(MAX_PITCH_RAD, ui.aimPitchRad - e.movementY * MOUSE_PITCH_SENS));
});
document.addEventListener("pointerlockchange", () => {
  const locked = document.pointerLockElement === renderer.domElement;
  crosshairEl.classList.toggle("visible", locked && isMouseAimMode());
});

// 快捷动作预设
let flipSign = 1;
document.querySelectorAll("[data-preset]").forEach((btn) => {
  btn.addEventListener("click", () => {
    const p = btn.dataset.preset;
    if (ui.chassisMode === "stop") setChassisMode("normal");
    if (p === "fwd") { sliderVx.value = "2200"; sliderVy.value = "0"; if (ui.chassisMode !== "gyro" && ui.chassisMode !== "mouse-gyro") sliderWz.value = "0"; }
    else if (p === "left") { sliderVx.value = "0"; sliderVy.value = "2200"; if (ui.chassisMode !== "gyro" && ui.chassisMode !== "mouse-gyro") sliderWz.value = "0"; }
    else if (p === "diag") { sliderVx.value = "1556"; sliderVy.value = "1556"; if (ui.chassisMode !== "gyro" && ui.chassisMode !== "mouse-gyro") sliderWz.value = "0"; }
    else if (p === "spin") { sliderVx.value = "0"; sliderVy.value = "0"; sliderWz.value = "2500"; }
    else if (p === "flip") {
      flipSign = -flipSign;
      sliderVx.value = String(2400 * flipSign);
      sliderVy.value = String(800 * flipSign);
      if (ui.chassisMode !== "gyro") sliderWz.value = "0";
    } else if (p === "zero") {
      sliderVx.value = "0"; sliderVy.value = "0";
      if (ui.chassisMode !== "gyro") sliderWz.value = "0";
    }
    syncSlidersDisplay();
  });
});

// 键盘 WASD + QE 遥控支持
const pressedKeys = new Set();
window.addEventListener("keydown", (e) => {
  if (e.target.tagName === "INPUT" || e.target.tagName === "SELECT") return;
  const k = e.key.toLowerCase();
  if (k === " ") {
    e.preventDefault();
    sliderVx.value = "0"; sliderVy.value = "0";
    if (ui.chassisMode !== "gyro") sliderWz.value = "0";
    syncSlidersDisplay();
    return;
  }
  if (["w", "a", "s", "d", "q", "e"].includes(k)) pressedKeys.add(k);
});
window.addEventListener("keyup", (e) => pressedKeys.delete(e.key.toLowerCase()));

// 视角预设
function setCameraPreset(preset) {
  ["cam-iso", "cam-top", "cam-wheel", "cam-follow"].forEach((id) =>
    document.getElementById(id).classList.toggle("active", id === `cam-${preset}`)
  );
  ui.followChassis = preset === "follow";
  const px = activeModel.root.position.x;
  const pz = activeModel.root.position.z;
  controls.target.set(px + 0.03, 0.14, pz);
  if (preset === "iso" || preset === "follow") camera.position.set(px + 0.86, 0.58, pz + 0.72);
  else if (preset === "top") camera.position.set(px, 1.55, pz + 0.001);
  else if (preset === "wheel") {
    controls.target.set(px + 0.18, 0.07, pz - 0.18);
    camera.position.set(px + 0.48, 0.24, pz - 0.44);
  }
  controls.update();
}
document.getElementById("cam-iso").addEventListener("click", () => setCameraPreset("iso"));
document.getElementById("cam-top").addEventListener("click", () => setCameraPreset("top"));
document.getElementById("cam-wheel").addEventListener("click", () => setCameraPreset("wheel"));
document.getElementById("cam-follow").addEventListener("click", () => setCameraPreset("follow"));

function teleportToSpawn(preset, team) {
  const sp = SPAWN_POINTS[preset]?.[team] || { worldX: 0, worldY: 0, yawDeg: 0 };
  simCore.worldX = sp.worldX;
  simCore.worldY = sp.worldY;
  simCore.worldYawRad = (sp.yawDeg * Math.PI) / 180.0;
  activeModel.root.position.set(simCore.worldX, 0, -simCore.worldY);
  activeModel.root.rotation.set(0, simCore.worldYawRad, 0);
  trailPoints.length = 0;
  rebuildTrailRibbon();
  ui.aimYawRad = simCore.worldYawRad;
  ui.aimPitchRad = 0.0;
  if (!isMouseAimMode()) {
    setCameraPreset(ui.followChassis ? "follow" : "iso");
  }
}

document.getElementById("btn-reset-pose").addEventListener("click", () => {
  teleportToSpawn(arenaSelect.value, ui.team);
});

async function checkProbeBridgeStatus() {
  try {
    const resp = await fetch("/api/probe/status", { cache: "no-store" });
    const data = await resp.json();
    if (!data.ok) {
      probeStatusBox.className = "status-box err";
      probeStatusBox.textContent = `EmberProbe Bridge 未就绪 [${data.code}]: ${data.message}`;
      return;
    }
    const s = data.sampling || {};
    probeStatusBox.className = "status-box" + (s.running ? " ok" : "");
    probeStatusBox.textContent = s.running
      ? `EmberProbe Bridge 已就绪 | Live Watch 采样运行中 (${s.mode || "active"})，点击上方按钮开始同步。`
      : `EmberProbe Bridge 已就绪 | 当前未开启 Live Watch（建议在侧边栏开启 30Hz 采样以复用持久连接）。`;
  } catch (_err) {
    probeStatusBox.className = "status-box err";
    probeStatusBox.textContent = "无法连接本地服务，请使用 `node sim/server.js` 打开本页面。";
  }
}

// --- 数据源切换与 EmberProbe 实时轮询 / Webview 消息监听 ---
function setSourceTab(tab) {
  ui.sourceMode = tab;
  document.getElementById("tab-virtual").classList.toggle("active", tab === "virtual");
  document.getElementById("tab-probe").classList.toggle("active", tab === "probe");
  document.getElementById("probe-panel").classList.toggle("hidden", tab !== "probe");
  document.getElementById("virtual-panel").classList.toggle("hidden", tab !== "virtual");
  if (tab === "probe") {
    if (ui.wasMouseMode) setChassisMode("normal");
    if (!ui.probePolling) checkProbeBridgeStatus();
  } else if (tab !== "probe" && ui.probePolling) {
    stopProbePolling("已切换回虚拟遥控模式。");
  }
}
document.getElementById("tab-virtual").addEventListener("click", () => setSourceTab("virtual"));
document.getElementById("tab-probe").addEventListener("click", () => setSourceTab("probe"));

function stopProbePolling(reason, isError = false) {
  ui.probePolling = false;
  if (ui.probeTimer) {
    clearTimeout(ui.probeTimer);
    ui.probeTimer = null;
  }
  btnProbeToggle.textContent = "开始读取 g_chassis_sim_telemetry";
  btnProbeToggle.classList.remove("active");
  probeStatusBox.className = "status-box" + (isError ? " err" : "");
  probeStatusBox.textContent = reason;
}

let latestProbeSnap = null;

async function pollProbeOnce() {
  if (!ui.probePolling) return;
  try {
    const resp = await fetch("/api/probe/read", { cache: "no-store" });
    const data = await resp.json();
    if (!data.ok) {
      if (data.busy) {
        // 上一帧尚未返回，跳过即可
      } else {
        // 严格遵循 EmberProbe 失败不盲目循环重试原则：遇到错误立即停止轮询并展示原因
        stopProbePolling(`采样已停止 [${data.code}]: ${data.message}`, true);
        return;
      }
    } else if (data.telemetry) {
      latestProbeSnap = data.telemetry;
      const t = data.telemetry;
      const modeNames = ["离线停止", "正常舵轮", "小陀螺", "UP停止", "异常停止"];
      const warnElf = data.firmwareConsistency === "mismatch" ? " ⚠️ ELF与板载固件不一致" : "";
      probeStatusBox.className = "status-box ok";
      const gimbalText = (Number(t.gimbal_online_mask) & 1) ? ` | YAW=${Number(t.gimbal_yaw_deg || 0).toFixed(1)}°` : "";
      const imuText = Number(t.imu_online) ? ` | IMU=${Number(t.imu_yaw_deg || 0).toFixed(1)}°` : "";
      probeStatusBox.textContent =
        `实时同步中 | seq=${t.seq} | tick=${t.tick_ms}ms | 模式=${modeNames[t.mode] || t.mode} | ` +
        `舵=0x${Number(t.steer_online_mask).toString(16)} 驱=0x${Number(t.drive_online_mask).toString(16)}${gimbalText}${imuText}${warnElf}`;
    }
  } catch (_err) {
    stopProbePolling("无法连接本地桥接服务。请使用 `node sim/server.js` 打开本页面。", true);
    return;
  }

  if (ui.probePolling) {
    const intervalMs = Number(document.getElementById("probe-interval").value) || 50;
    ui.probeTimer = setTimeout(pollProbeOnce, intervalMs);
  }
}

btnProbeToggle.addEventListener("click", () => {
  if (ui.probePolling) {
    stopProbePolling("已手动停止 EmberProbe 采样读取。");
  } else {
    ui.probePolling = true;
    btnProbeToggle.textContent = "停止实时读取";
    btnProbeToggle.classList.add("active");
    probeStatusBox.className = "status-box";
    probeStatusBox.textContent = "正在请求 EmberProbe 读取 g_chassis_sim_telemetry...";
    pollProbeOnce();
  }
});

// 预留给后续合入 EmberProbe VS Code Webview 直接推送消息使用：panel.webview.postMessage({ type: 'telemetry', telemetry })
window.addEventListener("message", (event) => {
  const msg = event.data;
  if (msg && msg.type === "telemetry" && msg.telemetry) {
    if (ui.sourceMode !== "probe") setSourceTab("probe");
    latestProbeSnap = msg.telemetry;
  }
});

// --- 外部 .glb / .gltf 导入与切换 ---
const gltfLoader = new GLTFLoader();
const glbFileInput = document.getElementById("glb-file-input");

function switchToModel(targetModel) {
  scene.remove(activeModel.root);
  activeModel = targetModel;
  scene.add(activeModel.root);
  document.getElementById("btn-builtin-model").classList.toggle("active", !activeModel.isCustomGlb);
  document.getElementById("btn-load-glb").classList.toggle("active", activeModel.isCustomGlb);
  applyCustomScale();
}

function applyCustomScale() {
  if (customModel) {
    const s = Number(glbScaleSel.value) || 1.0;
    customModel.modelContainer.scale.setScalar(s);
  }
}
glbScaleSel.addEventListener("change", applyCustomScale);

function loadGlbFile(file) {
  const url = URL.createObjectURL(file);
  glbBindStatus.className = "status-box";
  glbBindStatus.textContent = `正在加载模型 ${file.name} ...`;
  gltfLoader.load(
    url,
    (gltf) => {
      URL.revokeObjectURL(url);
      customModel = bindCustomGlbModel(gltf.scene);
      switchToModel(customModel);
      const okCount = customModel.foundTags.length;
      if (customModel.missingTags.length === 0) {
        glbBindStatus.className = "status-box ok";
        glbBindStatus.textContent = `已成功加载 ${file.name}，全部 8 个舵向/车轮节点已精确绑定！`;
      } else {
        glbBindStatus.className = "status-box err";
        glbBindStatus.textContent =
          `已加载 ${file.name}（匹配 ${okCount}/8 个节点）。未匹配节点: ${customModel.missingTags.join(", ")}。` +
          `请在 Blender 中按 steer_fl..rr / wheel_fl..rr 命名以启用独立转动。`;
      }
    },
    undefined,
    (err) => {
      URL.revokeObjectURL(url);
      glbBindStatus.className = "status-box err";
      glbBindStatus.textContent = `模型解析失败: ${err?.message || err}`;
    }
  );
}

document.getElementById("btn-builtin-model").addEventListener("click", () => switchToModel(builtinModel));
document.getElementById("btn-load-glb").addEventListener("click", () => glbFileInput.click());

// 红/蓝队伍配色切换（在 3V3 / 1V1 赛场下同步自动前往对应起始点）
const btnTeamBlue = document.getElementById("btn-team-blue");
const btnTeamRed = document.getElementById("btn-team-red");
function setTeam(team, autoSpawn = true) {
  ui.team = team;
  btnTeamBlue.classList.toggle("active", team === "blue");
  btnTeamRed.classList.toggle("active", team === "red");
  if (builtinModel.setTeamColor) builtinModel.setTeamColor(team);
  if (autoSpawn && (arenaSelect.value === "rmul_3v3" || arenaSelect.value === "rmul_1v1")) {
    teleportToSpawn(arenaSelect.value, team);
  }
}
btnTeamBlue.addEventListener("click", () => setTeam("blue", true));
btnTeamRed.addEventListener("click", () => setTeam("red", true));

const btnToggleVectors = document.getElementById("btn-toggle-vectors");
btnToggleVectors.addEventListener("click", () => {
  vectorOverlay.group.visible = !vectorOverlay.group.visible;
  btnToggleVectors.classList.toggle("active", vectorOverlay.group.visible);
});

const arenaSelect = document.getElementById("arena-select");
arenaSelect.addEventListener("change", () => loadArenaPreset(arenaSelect.value, true));
loadArenaPreset(arenaSelect.value, true);
glbFileInput.addEventListener("change", (e) => {
  if (e.target.files?.[0]) loadGlbFile(e.target.files[0]);
});

viewportWrap.addEventListener("dragover", (e) => {
  e.preventDefault();
  dropMask.classList.add("visible");
});
viewportWrap.addEventListener("dragleave", (e) => {
  if (e.target === viewportWrap || e.relatedTarget === null) dropMask.classList.remove("visible");
});
viewportWrap.addEventListener("drop", (e) => {
  e.preventDefault();
  dropMask.classList.remove("visible");
  const file = e.dataTransfer?.files?.[0];
  if (file) loadGlbFile(file);
});

// --- 自适应窗口与渲染主循环 ---
window.addEventListener("resize", () => {
  camera.aspect = container.clientWidth / container.clientHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(container.clientWidth, container.clientHeight);
});

const _projVec = new THREE.Vector3();
let lastTime = performance.now();
let frames = 0;
let fpsLastTime = lastTime;
const fpsEl = document.getElementById("fps-readout");
const poseReadout = document.getElementById("pose-readout");

function animate(now) {
  requestAnimationFrame(animate);
  const dt = Math.min((now - lastTime) / 1000.0, 0.05);
  lastTime = now;

  frames++;
  if (now - fpsLastTime >= 500) {
    fpsEl.textContent = `${Math.round((frames * 1000) / (now - fpsLastTime))} FPS`;
    frames = 0;
    fpsLastTime = now;
  }

  const prevX = activeModel.root.position.x;
  const prevZ = activeModel.root.position.z;

  const mouseAimActive = isMouseAimMode();
  let virtualGimbalYawRad = 0.0;
  let virtualGimbalPitchRad = 0.0;

  if (ui.sourceMode === "virtual") {
    let cmdVx = Number(sliderVx.value) || 0;
    let cmdVy = Number(sliderVy.value) || 0;
    let cmdWz = Number(sliderWz.value) || 0;

    const isGyroMode = (ui.chassisMode === "gyro" || ui.chassisMode === "mouse-gyro");
    // 虚拟模式功率包络：小陀螺分配一部分功率给自转，平移与总单轮上限自然低于纯直行
    const VIRTUAL_NORMAL_KEY_RPM = 2600.0;
    const VIRTUAL_GYRO_KEY_RPM = 1650.0;
    const VIRTUAL_GYRO_WZ_RPM = 2400.0;

    if (pressedKeys.size > 0 && ui.chassisMode !== "stop") {
      const kx = (pressedKeys.has("w") ? 1 : 0) - (pressedKeys.has("s") ? 1 : 0);
      const ky = (pressedKeys.has("a") ? 1 : 0) - (pressedKeys.has("d") ? 1 : 0);
      const kw = (pressedKeys.has("e") ? 1 : 0) - (pressedKeys.has("q") ? 1 : 0);
      const kLen = Math.hypot(kx, ky);
      if (kLen > 0) {
        // 单位圆归一化：确保舵轮斜向移动与前后/左右直行合速度严格一致
        const linSpeed = isGyroMode ? VIRTUAL_GYRO_KEY_RPM : VIRTUAL_NORMAL_KEY_RPM;
        cmdVx = (kx / kLen) * linSpeed;
        cmdVy = (ky / kLen) * linSpeed;
      }
      if (kw !== 0 && ui.chassisMode === "normal") cmdWz = kw * CHASSIS_NORMAL_WZ_MAX_RPM * 0.75;
    }

    if (isGyroMode) {
      // 小陀螺模式：滑块平移也按功率占比限制在合理上限内，避免比纯直行更快
      const linMag = Math.hypot(cmdVx, cmdVy);
      const gyroLinCap = 2000.0;
      if (linMag > gyroLinCap) {
        const s = gyroLinCap / linMag;
        cmdVx *= s;
        cmdVy *= s;
      }
    }

    if (mouseAimActive) {
      // 鼠标视角即枪管正前方：将云台系平移 (cmdVx, cmdVy) 变换回底盘本体坐标系
      const relYaw = wrapRadPi(ui.aimYawRad - simCore.worldYawRad);
      const cosR = Math.cos(relYaw);
      const sinR = Math.sin(relYaw);
      const bodyVx = cmdVx * cosR - cmdVy * sinR;
      const bodyVy = cmdVx * sinR + cmdVy * cosR;
      cmdVx = bodyVx;
      cmdVy = bodyVy;

      if (ui.chassisMode === "follow") {
        // 跟随模式：底盘自动消除与枪管的偏航夹角
        if (Math.abs(relYaw) > 0.035) {
          cmdWz = Math.max(-CHASSIS_NORMAL_WZ_MAX_RPM, Math.min(CHASSIS_NORMAL_WZ_MAX_RPM, -relYaw * 3200.0));
        } else {
          cmdWz = 0.0;
        }
      } else {
        // 鼠标小陀螺模式：底盘持续自转，枪管锁死鼠标视角
        cmdWz = VIRTUAL_GYRO_WZ_RPM;
      }

      simCore.stepVirtual(dt, { vx: cmdVx, vy: cmdVy, wz: cmdWz }, {
        enableMinorArc: chkMinorArc.checked,
        enableCosScale: chkCosScale.checked,
        steerResponseScale: Number(sliderResp.value) || 1.0,
        driveSpeedScale: Number(sliderDriveScale.value) || 2.0,
        commandLimit: isGyroMode ? 3600.0 : CHASSIS_DRIVE_MAX_RPM,
        enableGroundMove: chkGroundMove.checked,
        worldCentricTranslation: false,
        stopped: false,
      });

      // 用步进后的新底盘朝向刷新云台相对角，保证枪管绝对稳锁鼠标方向
      virtualGimbalYawRad = wrapRadPi(ui.aimYawRad - simCore.worldYawRad);
      virtualGimbalPitchRad = ui.aimPitchRad;
    } else {
      if (ui.chassisMode === "gyro") {
        cmdWz = VIRTUAL_GYRO_WZ_RPM;
      }

      simCore.stepVirtual(dt, { vx: cmdVx, vy: cmdVy, wz: cmdWz }, {
        enableMinorArc: chkMinorArc.checked,
        enableCosScale: chkCosScale.checked,
        steerResponseScale: Number(sliderResp.value) || 1.0,
        driveSpeedScale: Number(sliderDriveScale.value) || 2.0,
        commandLimit: isGyroMode ? 3600.0 : CHASSIS_DRIVE_MAX_RPM,
        enableGroundMove: chkGroundMove.checked,
        worldCentricTranslation: ui.chassisMode === "gyro" && chkWorldCentric.checked,
        stopped: ui.chassisMode === "stop",
      });
    }
  } else if (latestProbeSnap) {
    simCore.stepFromTelemetry(latestProbeSnap, dt, {
      enableGroundMove: chkGroundMove.checked,
      preferKinematicWhenOffline: chkFallbackKin.checked,
    });
  }

  // 赛场精准碰撞防穿模解算（仅在开启地面移动时生效）
  ui.lastHitWall = false;
  if (chkGroundMove.checked && activeCollider) {
    const colRes = activeCollider.resolveMove(prevX, prevZ, simCore.worldX, -simCore.worldY);
    simCore.worldX = colRes.x;
    simCore.worldY = -colRes.z;
    ui.lastHitWall = colRes.hit;
  }

  updateRobotVisuals(simCore, activeModel, vectorOverlay, {
    steerAxis: glbSteerAxisSel.value,
    wheelAxis: glbWheelAxisSel.value,
    gimbalYawZeroDeg: Number(inputYawZero.value) || 0,
    gimbalYawInvert: chkYawInvert.checked,
    virtualGimbalActive: mouseAimActive,
    virtualGimbalYawRad,
    virtualGimbalPitchRad,
  });

  // 相机控制：鼠标云台模式下第三人称紧跟枪管后方；常规模式下使用 OrbitControls
  if (mouseAimActive) {
    const rx = activeModel.root.position.x;
    const rz = activeModel.root.position.z;
    const fx = Math.cos(ui.aimYawRad);
    const fz = -Math.sin(ui.aimYawRad);
    const dist = 1.08;
    const camElev = Math.max(0.24, Math.min(0.95, 0.56 - Math.sin(ui.aimPitchRad) * 0.42));
    camera.position.set(rx - fx * dist, camElev, rz - fz * dist);
    camera.lookAt(rx + fx * 0.35, 0.24 + Math.sin(ui.aimPitchRad) * 0.25, rz + fz * 0.35);
  } else if (ui.followChassis) {
    const dx = activeModel.root.position.x - prevX;
    const dz = activeModel.root.position.z - prevZ;
    camera.position.x += dx;
    camera.position.z += dz;
    controls.target.x += dx;
    controls.target.z += dz;
    controls.update();
  } else {
    controls.update();
  }

  // 更新 3D 地面轨迹带
  if (chkGroundMove.checked) {
    const rx = activeModel.root.position.x;
    const rz = activeModel.root.position.z;
    const lastPt = trailPoints[trailPoints.length - 1];
    if (!lastPt || Math.hypot(rx - lastPt.x, rz - lastPt.z) > 0.025) {
      if (trailPoints.length >= MAX_TRAIL) trailPoints.shift();
      trailPoints.push({ x: rx, z: rz });
      rebuildTrailRibbon();
    }
  }

  renderer.render(scene, camera);

  // 更新 2D 屏幕轮位标签与遥测表
  const halfW = container.clientWidth * 0.5;
  const halfH = container.clientHeight * 0.5;

  for (let i = 0; i < 4; i++) {
    const m = simCore.modules[i];
    const meta = WHEEL_META[i];
    _projVec.set(meta.x, 0.19, -meta.y).applyMatrix4(activeModel.root.matrixWorld);
    _projVec.project(camera);

    const lbl = wheelLabels[i];
    if (_projVec.z > 1.0) {
      lbl.style.display = "none";
    } else {
      lbl.style.display = "block";
      lbl.style.left = `${_projVec.x * halfW + halfW}px`;
      lbl.style.top = `${-_projVec.y * halfH + halfH}px`;
      lbl.innerHTML = `${meta.key.toUpperCase()}(${meta.motorId}) ${m.currentAngleDeg.toFixed(0)}°` +
        (m.reversedDrive ? `<span class="rev-tag">REV</span>` : "");
    }

    const row = tableRows[i];
    row.tgt.textContent = `${m.targetAngleDeg.toFixed(1)}°`;
    row.cur.textContent = `${m.currentAngleDeg.toFixed(1)}°`;
    row.enc.textContent = `${Math.round(m.steerEncoderRaw)}`;
    row.err.textContent = `${m.angleErrorDeg.toFixed(1)}°/${m.cosScale.toFixed(2)}`;
    row.rpm.textContent = `${Math.round(m.targetSpeedRpm)}/${Math.round(m.actualSpeedRpm)}`;
    row.dir.textContent = m.reversedDrive ? "REV" : "FWD";
    row.dir.className = `c-dir ${m.reversedDrive ? "badge-rev" : "badge-fwd"}`;
  }

  // 将 yaw 归一化到 (-180°, +180°]，避免连续旋转时显示上万度
  let yawDeg = ((simCore.worldYawRad * DEG_PER_RAD) % 360 + 360) % 360;
  if (yawDeg > 180) yawDeg -= 360;
  const hitTag = ui.lastHitWall ? " | [碰撞阻挡]" : "";
  poseReadout.textContent =
    `坐标系: +X 车头(红) · +Y 左(绿) · +Z 上(蓝) | ` +
    `位姿 x=${simCore.worldX.toFixed(2)}m, y=${simCore.worldY.toFixed(2)}m, yaw=${yawDeg.toFixed(1)}° | ` +
    `车速 vx=${simCore.bodyVxMps.toFixed(2)}m/s, vy=${simCore.bodyVyMps.toFixed(2)}m/s, wz=${simCore.bodyWzCwRadS.toFixed(2)}rad/s${hitTag}`;
}

requestAnimationFrame(animate);
