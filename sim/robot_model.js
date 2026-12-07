/**
 * @file robot_model.js
 * @brief 高细节 RM 四舵轮步兵 3D 机械结构模型、三色矢量箭头图层与外部 .glb 节点自动绑定。
 *
 * Three.js 世界坐标与固件底盘坐标映射（严格右手正交系）：
 *   X_three = +X_rm (车头正前, 0°, 枪管严格朝向 +X)
 *   Y_three = +Z_rm (竖直向上)
 *   Z_three = -Y_rm (车体右侧；车体正左 +Y_rm 对应 -Z_three, 舵角 +90°)
 */

import * as THREE from "three";
import { GLTFLoader } from "./vendor/loaders/GLTFLoader.js";
import { WHEEL_META, DEFAULT_WHEEL_RADIUS_M, RAD_PER_DEG } from "./swerve_kinematics.js";

/** 创建倒角八边形碳板几何体（沿 Y 轴挤出，底面在 y=0） */
function createOctagonPlateGeo(halfSize, chamfer, thickness) {
  const s = halfSize;
  const c = chamfer;
  const shape = new THREE.Shape();
  shape.moveTo(-s + c, -s);
  shape.lineTo(s - c, -s);
  shape.lineTo(s, -s + c);
  shape.lineTo(s, s - c);
  shape.lineTo(s - c, s);
  shape.lineTo(-s + c, s);
  shape.lineTo(-s, s - c);
  shape.lineTo(-s, -s + c);
  shape.closePath();

  const geo = new THREE.ExtrudeGeometry(shape, {
    depth: thickness,
    bevelEnabled: true,
    bevelThickness: 0.0018,
    bevelSize: 0.0018,
    bevelSegments: 2,
  });
  geo.rotateX(-Math.PI * 0.5);
  return geo;
}

/** 创建官方 RM 小装甲板带两侧灯条凹口与四角倒角的本体几何体（面向 +X，居中于原点） */
function createRmArmorPlateGeo(width, height, thickness) {
  const hw = width * 0.5;
  const hh = height * 0.5;
  const c = 0.006;      // 四角小倒角
  const notchH = 0.029; // 两侧灯条凹口半高 (总高 58mm)
  const notchD = 0.0065;// 凹口内缩深度
  const slope = 0.006;  // 凹口斜过渡段

  const s = new THREE.Shape();
  s.moveTo(-hw + c, -hh);
  s.lineTo(hw - c, -hh);
  s.lineTo(hw, -hh + c);
  s.lineTo(hw, -notchH - slope);
  s.lineTo(hw - notchD, -notchH);
  s.lineTo(hw - notchD, notchH);
  s.lineTo(hw, notchH + slope);
  s.lineTo(hw, hh - c);
  s.lineTo(hw - c, hh);
  s.lineTo(-hw + c, hh);
  s.lineTo(-hw, hh - c);
  s.lineTo(-hw, notchH + slope);
  s.lineTo(-hw + notchD, notchH);
  s.lineTo(-hw + notchD, -notchH);
  s.lineTo(-hw, -notchH - slope);
  s.lineTo(-hw, -hh + c);
  s.closePath();

  const geo = new THREE.ExtrudeGeometry(s, {
    depth: thickness,
    bevelEnabled: true,
    bevelThickness: 0.0012,
    bevelSize: 0.0012,
    bevelSegments: 2,
  });
  geo.center();
  geo.rotateY(Math.PI * 0.5); // 挤出方向朝向 +X（装甲板正面朝外）
  return geo;
}

/** 构建高细节、符合真实机械结构的 RM 四舵轮步兵 3D 模型 */
export function buildBuiltinSwerveRobot() {
  const root = new THREE.Group();
  root.name = "swerve_robot_root";

  const chassisBase = new THREE.Group();
  chassisBase.name = "chassis_base";
  root.add(chassisBase);

  // PBR 机械材质库
  const carbonMat = new THREE.MeshStandardMaterial({ color: 0x1a212c, metalness: 0.35, roughness: 0.44 });
  const cncAlumMat = new THREE.MeshStandardMaterial({ color: 0xb6c4d4, metalness: 0.84, roughness: 0.25 });
  const darkMetalMat = new THREE.MeshStandardMaterial({ color: 0x26303f, metalness: 0.74, roughness: 0.34 });
  const anodizedAccentMat = new THREE.MeshStandardMaterial({ color: 0x2563eb, metalness: 0.78, roughness: 0.26 });
  const copperMat = new THREE.MeshStandardMaterial({ color: 0xd97706, metalness: 0.86, roughness: 0.24 });
  const tireMat = new THREE.MeshStandardMaterial({ color: 0x14181f, metalness: 0.06, roughness: 0.92 });
  const treadMat = new THREE.MeshStandardMaterial({ color: 0x232b36, metalness: 0.1, roughness: 0.84 });
  const teamLedMat = new THREE.MeshStandardMaterial({ color: 0x38bdf8, emissive: 0x0ea5e9, emissiveIntensity: 1.45 });
  const hopperMat = new THREE.MeshStandardMaterial({
    color: 0x334155,
    metalness: 0.2,
    roughness: 0.22,
    transparent: true,
    opacity: 0.72,
  });
  const lensMat = new THREE.MeshStandardMaterial({
    color: 0x0ea5e9,
    metalness: 0.9,
    roughness: 0.08,
    emissive: 0x0369a1,
    emissiveIntensity: 0.55,
  });

  const wheelY = DEFAULT_WHEEL_RADIUS_M; // 0.055m
  const lowerDeckY = wheelY + 0.076;     // 0.131m：完全高于轮胎顶(0.110m)与舵叉桥(0.123m)，杜绝穿模
  const upperDeckY = wheelY + 0.118;     // 0.173m

  // ==================== 1. 双层碳纤维底盘框架、CNC 立柱与电控舱 ====================
  const lowerDeck = new THREE.Mesh(createOctagonPlateGeo(0.202, 0.048, 0.007), carbonMat);
  lowerDeck.position.y = lowerDeckY;
  lowerDeck.castShadow = true;
  lowerDeck.receiveShadow = true;
  chassisBase.add(lowerDeck);

  const upperDeck = new THREE.Mesh(createOctagonPlateGeo(0.196, 0.045, 0.007), carbonMat);
  upperDeck.position.y = upperDeckY;
  upperDeck.castShadow = true;
  upperDeck.receiveShadow = true;
  chassisBase.add(upperDeck);

  // 8 根 CNC 铝合金立柱连接上下碳板
  const standoffH = upperDeckY - lowerDeckY;
  const standoffGeo = new THREE.CylinderGeometry(0.006, 0.006, standoffH, 12);
  const standoffCoords = [
    [0.132, 0.175], [0.175, 0.132], [-0.132, 0.175], [-0.175, 0.132],
    [0.132, -0.175], [0.175, -0.132], [-0.132, -0.175], [-0.175, -0.132],
  ];
  for (const [sx, sz] of standoffCoords) {
    const post = new THREE.Mesh(standoffGeo, cncAlumMat);
    post.position.set(sx, lowerDeckY + standoffH * 0.5 + 0.003, sz);
    chassisBase.add(post);
  }

  // 主控盒 + 超级电容阵列（夹在上下碳板之间）
  const midDeckY = lowerDeckY + standoffH * 0.5 + 0.003;
  const mcuBox = new THREE.Mesh(new THREE.BoxGeometry(0.125, 0.032, 0.115), darkMetalMat);
  mcuBox.position.set(0.02, midDeckY, 0);
  chassisBase.add(mcuBox);

  const capGeo = new THREE.CylinderGeometry(0.012, 0.012, 0.075, 14);
  capGeo.rotateZ(Math.PI * 0.5);
  for (let c = -2; c <= 2; c++) {
    const cap = new THREE.Mesh(capGeo, anodizedAccentMat);
    cap.position.set(-0.105, midDeckY, c * 0.028);
    chassisBase.add(cap);
  }

  // ==================== 2. 四面官方 DJI AM01 小装甲板原模（纯黑亚光本体 + 抠图纯白3号 + 两侧高亮规范灯条） ====================
  const armorBodyMat = new THREE.MeshStandardMaterial({ color: 0x0b0e13, metalness: 0.18, roughness: 0.62 });
  const armorHousingMat = new THREE.MeshStandardMaterial({ color: 0x131720, metalness: 0.3, roughness: 0.52 });

  // 从官方 armor_3.png 自动抠出中间纯白 "3" 字形（剔除四周白边与四角圆孔，保持 100% 官方字体）
  const createCleanNumeralTexture = () => {
    const canvas = document.createElement("canvas");
    canvas.width = 512;
    canvas.height = 512;
    const ctx = canvas.getContext("2d");
    const tex = new THREE.CanvasTexture(canvas);
    tex.colorSpace = THREE.SRGBColorSpace;

    const img = new Image();
    img.onload = () => {
      const tmp = document.createElement("canvas");
      tmp.width = 512;
      tmp.height = 512;
      const tctx = tmp.getContext("2d");
      tctx.drawImage(img, 0, 0, 512, 512);
      const src = tctx.getImageData(0, 0, 512, 512);
      const dst = ctx.createImageData(512, 512);
      const sd = src.data;
      const dd = dst.data;

      // 仅保留中间数字区域（避开外白边和四角圆孔），白色像素输出为纯白不透明，其余全透明
      for (let y = 0; y < 512; y++) {
        const ny = y / 512;
        for (let x = 0; x < 512; x++) {
          const nx = x / 512;
          const idx = (y * 512 + x) * 4;
          const lum = (sd[idx] + sd[idx + 1] + sd[idx + 2]) / 3;
          const inNumberBox = nx > 0.22 && nx < 0.78 && ny > 0.08 && ny < 0.92;
          if (inNumberBox && lum > 140) {
            dd[idx] = 248;
            dd[idx + 1] = 250;
            dd[idx + 2] = 252;
            dd[idx + 3] = 255;
          } else {
            dd[idx + 3] = 0;
          }
        }
      }
      ctx.putImageData(dst, 0, 0);
      tex.needsUpdate = true;
    };
    img.src = "./assets/armor_3.png";
    return tex;
  };

  const armorStickerMat = new THREE.MeshStandardMaterial({
    map: createCleanNumeralTexture(),
    transparent: true,
    alphaTest: 0.15,
    roughness: 0.45,
    metalness: 0.05,
    polygonOffset: true,
    polygonOffsetFactor: -2,
  });

  // 高饱和纯色装甲板灯条材质（关闭 ACES 色调映射防止过曝发粉/发白）
  const armorLightMat = new THREE.MeshBasicMaterial({
    color: 0x0068ff,
    toneMapped: false,
  });

  const armorMounts = [];
  const armorConfigs = [
    { x: 0.236, z: 0, rotY: 0 },
    { x: -0.236, z: 0, rotY: Math.PI },
    { x: 0, z: -0.236, rotY: Math.PI * 0.5 },
    { x: 0, z: 0.236, rotY: -Math.PI * 0.5 },
  ];
  for (const ac of armorConfigs) {
    const armorGroup = new THREE.Group();
    armorGroup.position.set(ac.x, midDeckY - 0.014, ac.z);
    armorGroup.rotation.y = ac.rotY;

    const arm = new THREE.Mesh(new THREE.BoxGeometry(0.044, 0.02, 0.068), cncAlumMat);
    arm.position.set(-0.036, 0.004, 0);
    armorGroup.add(arm);

    chassisBase.add(armorGroup);
    armorMounts.push(armorGroup);
  }

  // 异步加载官方 AM01 小装甲板原模并挂载到四面
  const am01Loader = new GLTFLoader();
  am01Loader.load("./assets/am01_armor.glb", (gltf) => {
    const template = gltf.scene;
    template.traverse((obj) => {
      if (!obj.isMesh) return;
      obj.castShadow = true;
      obj.receiveShadow = true;
      if (obj.name.includes("lightbar")) {
        obj.material = armorLightMat;
      } else if (obj.name.includes("strike_plate")) {
        obj.material = armorBodyMat;
      } else {
        obj.material = armorHousingMat;
      }
    });

    // 纯白透明抠图 3 号数字（铺满前打击板中央，左右刚好留出官方灯条，无白边无圆孔）
    const stickerGeo = new THREE.PlaneGeometry(0.114, 0.114);
    stickerGeo.rotateY(Math.PI * 0.5);

    for (const mount of armorMounts) {
      const am01Clone = template.clone(true);
      mount.add(am01Clone);

      const stickerMesh = new THREE.Mesh(stickerGeo, armorStickerMat);
      stickerMesh.position.set(0.0124, 0.0014, 0);
      stickerMesh.rotation.z = (15.0 * Math.PI) / 180.0;
      mount.add(stickerMesh);

      // 完整贯通的纯色高饱和灯条（位于官方灯框正面净空外侧，避免被黑框遮断或重面穿模）
      for (const side of [-1, 1]) {
        const cleanBar = new THREE.Mesh(new THREE.BoxGeometry(0.0038, 0.056, 0.0068), armorLightMat);
        cleanBar.position.set(0.0156, 0.0012, side * 0.0622);
        cleanBar.rotation.z = (15.0 * Math.PI) / 180.0;
        mount.add(cleanBar);
      }
    }
  });

  // ==================== 3. 四组舵轮模组（顶部 GM6020 + CNC 舵叉 + 轮轴内侧同轴横置 M3508） ====================
  const steerNodes = [];
  const wheelNodes = [];

  for (const meta of WHEEL_META) {
    const posX = meta.x;
    const posZ = -meta.y;

    // 上碳板上的舵轮轴承座法兰
    const mountFlange = new THREE.Mesh(new THREE.CylinderGeometry(0.041, 0.045, 0.012, 24), cncAlumMat);
    mountFlange.position.set(posX, upperDeckY + 0.01, posZ);
    chassisBase.add(mountFlange);

    // 舵向旋转组 (绕局部 +Y_three 旋转)
    const steerGroup = new THREE.Group();
    steerGroup.name = `steer_${meta.key}`;
    steerGroup.position.set(posX, wheelY, posZ);
    steerGroup.userData.baseQuat = steerGroup.quaternion.clone();
    chassisBase.add(steerGroup);

    // 顶部 GM6020 舵向电机（坐落在上碳板法兰上方）
    const gmBodyY = upperDeckY - wheelY + 0.032; // ~0.150m
    const gmBody = new THREE.Mesh(new THREE.CylinderGeometry(0.034, 0.034, 0.032, 24), darkMetalMat);
    gmBody.position.set(0, gmBodyY, 0);
    gmBody.castShadow = true;
    steerGroup.add(gmBody);

    const gmCopper = new THREE.Mesh(new THREE.CylinderGeometry(0.0348, 0.0348, 0.008, 24), copperMat);
    gmCopper.position.set(0, gmBodyY, 0);
    steerGroup.add(gmCopper);

    const gmCap = new THREE.Mesh(new THREE.CylinderGeometry(0.026, 0.03, 0.007, 20), cncAlumMat);
    gmCap.position.set(0, gmBodyY + 0.019, 0);
    steerGroup.add(gmCap);

    // 舵向中心转轴（贯通上下碳板至舵叉桥）
    const steerShaftH = gmBodyY - 0.064;
    const steerShaft = new THREE.Mesh(new THREE.CylinderGeometry(0.016, 0.016, steerShaftH, 16), cncAlumMat);
    steerShaft.position.set(0, 0.064 + steerShaftH * 0.5, 0);
    steerGroup.add(steerShaft);

    // CNC 舵叉顶桥（位于 y=0.064，低于下碳板 y=0.076，留出 12mm 旋转净空，无穿模）
    const yokeBridge = new THREE.Mesh(new THREE.BoxGeometry(0.056, 0.011, 0.062), cncAlumMat);
    yokeBridge.position.set(0, 0.064, 0);
    yokeBridge.castShadow = true;
    steerGroup.add(yokeBridge);

    // 两侧 CNC 舵叉臂（夹住轮子，z = ±0.025）
    const motorSide = meta.y > 0 ? 1 : -1; // 默认将 M3508 放在偏向车体内侧的轮轴端
    for (const side of [-1, 1]) {
      const arm = new THREE.Mesh(new THREE.BoxGeometry(0.028, 0.068, 0.008), cncAlumMat);
      arm.position.set(0, 0.032, side * 0.025);
      arm.castShadow = true;
      steerGroup.add(arm);

      const axleBoss = new THREE.Mesh(new THREE.CylinderGeometry(0.016, 0.016, 0.012, 18), darkMetalMat);
      axleBoss.rotation.x = Math.PI * 0.5;
      axleBoss.position.set(0, 0, side * 0.026);
      steerGroup.add(axleBoss);
    }

    // 轮轴端同轴横置 M3508 驱动电机 + 行星减速箱（沿 Z 轴与轮心 y=0 同轴直驱，完全符合真实结构）
    const gearbox = new THREE.Mesh(new THREE.CylinderGeometry(0.019, 0.02, 0.014, 20), cncAlumMat);
    gearbox.rotation.x = Math.PI * 0.5;
    gearbox.position.set(0, 0, motorSide * 0.036);
    steerGroup.add(gearbox);

    const m3508Body = new THREE.Mesh(new THREE.CylinderGeometry(0.021, 0.021, 0.032, 22), darkMetalMat);
    m3508Body.rotation.x = Math.PI * 0.5;
    m3508Body.position.set(0, 0, motorSide * 0.058);
    m3508Body.castShadow = true;
    steerGroup.add(m3508Body);

    const m3508Copper = new THREE.Mesh(new THREE.CylinderGeometry(0.0215, 0.0215, 0.006, 22), copperMat);
    m3508Copper.rotation.x = Math.PI * 0.5;
    m3508Copper.position.set(0, 0, motorSide * 0.054);
    steerGroup.add(m3508Copper);

    const m3508Cap = new THREE.Mesh(new THREE.CylinderGeometry(0.017, 0.02, 0.006, 18), anodizedAccentMat);
    m3508Cap.rotation.x = Math.PI * 0.5;
    m3508Cap.position.set(0, 0, motorSide * 0.076);
    steerGroup.add(m3508Cap);

    // 驱动轮旋转组 (绕局部 -Z_three 滚动时车轮向局部 +X 前进)
    const wheelGroup = new THREE.Group();
    wheelGroup.name = `wheel_${meta.key}`;
    wheelGroup.userData.baseQuat = wheelGroup.quaternion.clone();
    steerGroup.add(wheelGroup);

    const tire = new THREE.Mesh(
      new THREE.CylinderGeometry(DEFAULT_WHEEL_RADIUS_M, DEFAULT_WHEEL_RADIUS_M, 0.036, 32),
      tireMat
    );
    tire.rotation.x = Math.PI * 0.5;
    tire.castShadow = true;
    wheelGroup.add(tire);

    // 12 块防滑胶胎花纹块
    const treadGeo = new THREE.BoxGeometry(0.01, 0.0045, 0.037);
    for (let t = 0; t < 12; t++) {
      const ang = (t * Math.PI * 2) / 12;
      const lug = new THREE.Mesh(treadGeo, treadMat);
      lug.position.set(
        Math.cos(ang) * (DEFAULT_WHEEL_RADIUS_M - 0.001),
        Math.sin(ang) * (DEFAULT_WHEEL_RADIUS_M - 0.001),
        0
      );
      lug.rotation.z = ang + Math.PI * 0.5;
      wheelGroup.add(lug);
    }

    // CNC 铝合金轮毂 + 6 辐条 + 中心锁母
    const rimOuter = new THREE.Mesh(new THREE.CylinderGeometry(0.035, 0.035, 0.038, 24), cncAlumMat);
    rimOuter.rotation.x = Math.PI * 0.5;
    wheelGroup.add(rimOuter);

    const rimInner = new THREE.Mesh(new THREE.CylinderGeometry(0.027, 0.027, 0.039, 20), darkMetalMat);
    rimInner.rotation.x = Math.PI * 0.5;
    wheelGroup.add(rimInner);

    for (let k = 0; k < 6; k++) {
      const ang = (k * Math.PI) / 3;
      const spoke = new THREE.Mesh(new THREE.BoxGeometry(0.007, 0.054, 0.04), anodizedAccentMat);
      spoke.rotation.z = ang;
      wheelGroup.add(spoke);
    }

    const lockNut = new THREE.Mesh(new THREE.CylinderGeometry(0.009, 0.009, 0.042, 6), copperMat);
    lockNut.rotation.x = Math.PI * 0.5;
    wheelGroup.add(lockNut);

    steerNodes.push(steerGroup);
    wheelNodes.push(wheelGroup);
  }

  // ==================== 4. 竞赛级云台总成（精干半长枪管 + 双摩擦轮 + U型架 + 弹仓） ====================
  const yawPedestal = new THREE.Mesh(new THREE.CylinderGeometry(0.066, 0.08, 0.024, 28), darkMetalMat);
  yawPedestal.position.set(0, upperDeckY + 0.018, 0);
  chassisBase.add(yawPedestal);

  const yawBearing = new THREE.Mesh(new THREE.CylinderGeometry(0.06, 0.06, 0.012, 28), cncAlumMat);
  yawBearing.position.set(0, upperDeckY + 0.034, 0);
  chassisBase.add(yawBearing);

  // 云台 YAW 旋转组（默认 0° 枪管严格朝向车头 +X）
  const gimbalYawGroup = new THREE.Group();
  gimbalYawGroup.name = "gimbal_yaw";
  gimbalYawGroup.position.set(0, upperDeckY + 0.04, 0);
  gimbalYawGroup.userData.baseQuat = gimbalYawGroup.quaternion.clone();
  chassisBase.add(gimbalYawGroup);

  const turretPlate = new THREE.Mesh(createOctagonPlateGeo(0.088, 0.02, 0.007), carbonMat);
  turretPlate.castShadow = true;
  gimbalYawGroup.add(turretPlate);

  // 后置 17mm 弹仓（位于 -X 后侧）
  const hopper = new THREE.Mesh(new THREE.BoxGeometry(0.105, 0.088, 0.118), hopperMat);
  hopper.position.set(-0.068, 0.052, 0);
  hopper.castShadow = true;
  gimbalYawGroup.add(hopper);

  const hopperFrame = new THREE.Mesh(new THREE.BoxGeometry(0.11, 0.009, 0.122), cncAlumMat);
  hopperFrame.position.set(-0.068, 0.097, 0);
  gimbalYawGroup.add(hopperFrame);

  // U 型 CNC 云台立臂
  const pitchPivotY = 0.106;
  const pitchPivotX = 0.012;
  for (const side of [-1, 1]) {
    const tower = new THREE.Mesh(new THREE.BoxGeometry(0.032, 0.112, 0.013), cncAlumMat);
    tower.position.set(pitchPivotX, 0.058, side * 0.074);
    tower.castShadow = true;
    gimbalYawGroup.add(tower);
  }

  // 右侧 Pitch GM6020 电机
  const pitchMotor = new THREE.Mesh(new THREE.CylinderGeometry(0.03, 0.03, 0.026, 22), darkMetalMat);
  pitchMotor.rotation.x = Math.PI * 0.5;
  pitchMotor.position.set(pitchPivotX, pitchPivotY, 0.09);
  gimbalYawGroup.add(pitchMotor);

  const pitchMotorRing = new THREE.Mesh(new THREE.CylinderGeometry(0.0306, 0.0306, 0.006, 22), copperMat);
  pitchMotorRing.rotation.x = Math.PI * 0.5;
  pitchMotorRing.position.set(pitchPivotX, pitchPivotY, 0.09);
  gimbalYawGroup.add(pitchMotorRing);

  // 云台 PITCH 俯仰组
  const gimbalPitchGroup = new THREE.Group();
  gimbalPitchGroup.name = "gimbal_pitch";
  gimbalPitchGroup.position.set(pitchPivotX, pitchPivotY, 0);
  gimbalPitchGroup.userData.baseQuat = gimbalPitchGroup.quaternion.clone();
  gimbalYawGroup.add(gimbalPitchGroup);

  // 紧凑型双摩擦轮发射壳体
  const shooterHousing = new THREE.Mesh(new THREE.BoxGeometry(0.102, 0.052, 0.116), carbonMat);
  shooterHousing.position.set(0.03, 0, 0);
  shooterHousing.castShadow = true;
  gimbalPitchGroup.add(shooterHousing);

  for (const side of [-1, 1]) {
    const fw = new THREE.Mesh(new THREE.CylinderGeometry(0.025, 0.025, 0.014, 20), anodizedAccentMat);
    fw.position.set(0.054, 0.003, side * 0.042);
    gimbalPitchGroup.add(fw);
  }

  // 精干半长主枪管（长度减半至 0.125m，严格沿 +X 前指）
  const barrelMain = new THREE.Mesh(new THREE.CylinderGeometry(0.011, 0.013, 0.125, 20), cncAlumMat);
  barrelMain.rotation.z = -Math.PI * 0.5;
  barrelMain.position.set(0.132, 0.003, 0);
  barrelMain.castShadow = true;
  gimbalPitchGroup.add(barrelMain);

  const barrelJacket = new THREE.Mesh(new THREE.CylinderGeometry(0.016, 0.016, 0.046, 16), darkMetalMat);
  barrelJacket.rotation.z = -Math.PI * 0.5;
  barrelJacket.position.set(0.104, 0.003, 0);
  gimbalPitchGroup.add(barrelJacket);

  const muzzleRing = new THREE.Mesh(new THREE.CylinderGeometry(0.015, 0.015, 0.016, 20), anodizedAccentMat);
  muzzleRing.rotation.z = -Math.PI * 0.5;
  muzzleRing.position.set(0.196, 0.003, 0);
  gimbalPitchGroup.add(muzzleRing);

  // 顶部自瞄工业相机 + 光学镜头
  const camBody = new THREE.Mesh(new THREE.BoxGeometry(0.052, 0.034, 0.04), darkMetalMat);
  camBody.position.set(0.038, 0.043, 0);
  gimbalPitchGroup.add(camBody);

  const camLens = new THREE.Mesh(new THREE.CylinderGeometry(0.013, 0.014, 0.02, 18), lensMat);
  camLens.rotation.z = -Math.PI * 0.5;
  camLens.position.set(0.072, 0.043, 0);
  gimbalPitchGroup.add(camLens);

  /** 动态切换红方 / 蓝方装甲板与点缀配色 */
  const setTeamColor = (team) => {
    if (team === "red") {
      teamLedMat.color.setHex(0xff1010);
      teamLedMat.emissive.setHex(0xef0000);
      armorLightMat.color.setHex(0xff0a0a);
      anodizedAccentMat.color.setHex(0xdc2626);
    } else {
      teamLedMat.color.setHex(0x0077ff);
      teamLedMat.emissive.setHex(0x0066ff);
      armorLightMat.color.setHex(0x0068ff);
      anodizedAccentMat.color.setHex(0x2563eb);
    }
  };
  setTeamColor("blue");

  return {
    root,
    modelContainer: chassisBase,
    steerNodes,
    wheelNodes,
    gimbalYawNode: gimbalYawGroup,
    gimbalPitchNode: gimbalPitchGroup,
    setTeamColor,
    isCustomGlb: false,
    matchedSummary: "高细节 RM 四舵轮步兵 3D 模型 (0.317m × 0.317m)",
  };
}

/** 自动扫描并绑定用户导入的 .glb / .gltf 模型层级节点 */
export function bindCustomGlbModel(gltfScene) {
  const root = new THREE.Group();
  root.name = "custom_glb_root";

  const modelContainer = new THREE.Group();
  modelContainer.name = "custom_glb_scale_container";
  modelContainer.add(gltfScene);
  root.add(modelContainer);

  const byLowerName = new Map();
  gltfScene.traverse((obj) => {
    if (obj.isMesh) {
      obj.castShadow = true;
      obj.receiveShadow = true;
    }
    if (obj.name) {
      byLowerName.set(obj.name.trim().toLowerCase(), obj);
    }
  });

  const pickNode = (candidates) => {
    for (const c of candidates) {
      if (byLowerName.has(c)) return byLowerName.get(c);
    }
    for (const [name, obj] of byLowerName.entries()) {
      if (candidates.some((c) => name.includes(c))) return obj;
    }
    return null;
  };

  const steerNodes = [];
  const wheelNodes = [];
  const foundTags = [];
  const missingTags = [];

  for (const meta of WHEEL_META) {
    const k = meta.key;
    const id = meta.motorId;
    const steerObj = pickNode([`steer_${k}`, `${k}_steer`, `steer${k}`, `steer_${id}`]);
    const wheelObj = pickNode([`wheel_${k}`, `${k}_wheel`, `wheel${k}`, `wheel_${id}`]);

    if (steerObj) {
      steerObj.userData.baseQuat = steerObj.quaternion.clone();
      foundTags.push(`steer_${k}(${steerObj.name})`);
    } else {
      missingTags.push(`steer_${k}`);
    }

    if (wheelObj) {
      wheelObj.userData.baseQuat = wheelObj.quaternion.clone();
      foundTags.push(`wheel_${k}(${wheelObj.name})`);
    } else {
      missingTags.push(`wheel_${k}`);
    }

    steerNodes.push(steerObj);
    wheelNodes.push(wheelObj);
  }

  const gimbalYawNode = pickNode(["gimbal_yaw", "yaw_link", "turret_yaw"]);
  if (gimbalYawNode) {
    gimbalYawNode.userData.baseQuat = gimbalYawNode.quaternion.clone();
  }
  const gimbalPitchNode = pickNode(["gimbal_pitch", "pitch_link", "turret_pitch"]);
  if (gimbalPitchNode) {
    gimbalPitchNode.userData.baseQuat = gimbalPitchNode.quaternion.clone();
  }

  return {
    root,
    modelContainer,
    steerNodes,
    wheelNodes,
    gimbalYawNode,
    gimbalPitchNode,
    isCustomGlb: true,
    foundTags,
    missingTags,
  };
}

/** 创建四轮矢量箭头叠加层（纯运动学方向、劣弧目标方向、当前实际推力矢量） */
export function createWheelVectorsOverlay() {
  const group = new THREE.Group();
  group.name = "wheel_vectors_overlay";

  const items = WHEEL_META.map((meta) => {
    const anchor = new THREE.Group();
    anchor.position.set(meta.x, 0.012, -meta.y);
    group.add(anchor);

    const dirX = new THREE.Vector3(1, 0, 0);
    const origin = new THREE.Vector3(0, 0, 0);

    const kinArrow = new THREE.ArrowHelper(dirX, origin, 0.16, 0x22d3ee, 0.036, 0.022);
    const targetArrow = new THREE.ArrowHelper(dirX, origin, 0.15, 0xf59e0b, 0.034, 0.02);
    targetArrow.position.y = 0.004;
    const actualArrow = new THREE.ArrowHelper(dirX, origin, 0.18, 0x10b981, 0.042, 0.026);
    actualArrow.position.y = 0.008;

    anchor.add(kinArrow, targetArrow, actualArrow);
    return { anchor, kinArrow, targetArrow, actualArrow };
  });

  return { group, items };
}

const AXIS_VECTORS = {
  x: new THREE.Vector3(1, 0, 0),
  "-x": new THREE.Vector3(-1, 0, 0),
  y: new THREE.Vector3(0, 1, 0),
  "-y": new THREE.Vector3(0, -1, 0),
  z: new THREE.Vector3(0, 0, 1),
  "-z": new THREE.Vector3(0, 0, -1),
};

const _tmpQuat = new THREE.Quaternion();
const _tmpDir = new THREE.Vector3();

/** 根据仿真状态刷新 3D 车体、8 个舵轮关节、云台 YAW/PITCH 以及 12 根矢量箭头 */
export function updateRobotVisuals(simCore, activeModel, vectorOverlay, axisCfg) {
  const poseX = simCore.worldX;
  const poseZ = -simCore.worldY;
  activeModel.root.position.set(poseX, 0, poseZ);
  activeModel.root.rotation.set(0, simCore.worldYawRad, 0);

  vectorOverlay.group.position.copy(activeModel.root.position);
  vectorOverlay.group.rotation.copy(activeModel.root.rotation);

  const steerAxisKey = activeModel.isCustomGlb ? axisCfg.steerAxis : "y";
  const wheelAxisKey = activeModel.isCustomGlb ? axisCfg.wheelAxis : "-z";
  const steerAxis = AXIS_VECTORS[steerAxisKey] || AXIS_VECTORS.y;
  const wheelAxis = AXIS_VECTORS[wheelAxisKey] || AXIS_VECTORS["-z"];

  if (activeModel.gimbalYawNode && activeModel.gimbalYawNode.userData.baseQuat) {
    let yawRad = 0.0;
    if (axisCfg.virtualGimbalActive) {
      yawRad = Number(axisCfg.virtualGimbalYawRad) || 0.0;
    } else if ((simCore.gimbalOnlineMask & 1) !== 0) {
      const yawZeroDeg = Number(axisCfg.gimbalYawZeroDeg) || 0;
      const yawSign = axisCfg.gimbalYawInvert ? -1 : 1;
      yawRad = yawSign * (simCore.gimbalYawDeg - yawZeroDeg) * RAD_PER_DEG;
    }
    _tmpQuat.setFromAxisAngle(steerAxis, yawRad);
    activeModel.gimbalYawNode.quaternion.copy(activeModel.gimbalYawNode.userData.baseQuat).multiply(_tmpQuat);
  }

  if (activeModel.gimbalPitchNode && activeModel.gimbalPitchNode.userData.baseQuat) {
    const pitchRad = axisCfg.virtualGimbalActive ? (Number(axisCfg.virtualGimbalPitchRad) || 0.0) : 0.0;
    _tmpQuat.setFromAxisAngle(AXIS_VECTORS.z, pitchRad);
    activeModel.gimbalPitchNode.quaternion.copy(activeModel.gimbalPitchNode.userData.baseQuat).multiply(_tmpQuat);
  }

  for (let i = 0; i < 4; i++) {
    const m = simCore.modules[i];
    const steerNode = activeModel.steerNodes[i];
    const wheelNode = activeModel.wheelNodes[i];

    if (steerNode) {
      const steerRad = m.currentAngleDeg * RAD_PER_DEG;
      _tmpQuat.setFromAxisAngle(steerAxis, steerRad);
      steerNode.quaternion.copy(steerNode.userData.baseQuat).multiply(_tmpQuat);
    }

    if (wheelNode) {
      _tmpQuat.setFromAxisAngle(wheelAxis, m.wheelRollRad);
      wheelNode.quaternion.copy(wheelNode.userData.baseQuat).multiply(_tmpQuat);
    }

    const vItem = vectorOverlay.items[i];
    const hasKin = m.kinematicSpeedRpm >= 20.0;
    vItem.kinArrow.visible = hasKin;
    if (hasKin) {
      const kinRad = m.kinematicAngleDeg * RAD_PER_DEG;
      _tmpDir.set(Math.cos(kinRad), 0, -Math.sin(kinRad));
      vItem.kinArrow.setDirection(_tmpDir);
      const kinLen = 0.08 + Math.min(0.22, (m.kinematicSpeedRpm / 5000.0) * 0.16);
      vItem.kinArrow.setLength(kinLen, 0.032, 0.018);
    }

    const tgtRad = m.targetAngleDeg * RAD_PER_DEG;
    _tmpDir.set(Math.cos(tgtRad), 0, -Math.sin(tgtRad));
    vItem.targetArrow.setDirection(_tmpDir);
    vItem.targetArrow.setLength(0.13, 0.028, 0.016);

    const curRad = m.currentAngleDeg * RAD_PER_DEG;
    const sign = m.actualSpeedRpm >= 0 ? 1.0 : -1.0;
    const speedAbs = Math.abs(m.actualSpeedRpm);
    if (speedAbs > 15.0) {
      _tmpDir.set(Math.cos(curRad) * sign, 0, -Math.sin(curRad) * sign);
      vItem.actualArrow.setDirection(_tmpDir);
      const actLen = 0.07 + Math.min(0.24, (speedAbs / 5000.0) * 0.18);
      vItem.actualArrow.setLength(actLen, 0.038, 0.022);
      vItem.actualArrow.setColor(m.reversedDrive ? 0xf43f5e : 0x10b981);
    } else {
      _tmpDir.set(Math.cos(curRad), 0, -Math.sin(curRad));
      vItem.actualArrow.setDirection(_tmpDir);
      vItem.actualArrow.setLength(0.09, 0.026, 0.016);
      vItem.actualArrow.setColor(0x10b981);
    }
  }
}
