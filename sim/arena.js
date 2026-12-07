/**
 * @file arena.js
 * @brief 明亮清晰的 RM 室内训练/竞赛场地（环氧地坪刻度纹理、中心增益区标线、红蓝出发区、围栏护板与立柱）。
 *
 * 坐标系：X_three = +X_rm (前), Y_three = +Z_rm (上), Z_three = -Y_rm (右)
 */

import * as THREE from "three";

/** 生成高清程序化 RM 环氧地坪纹理（每块 1m × 1m 含 0.2m 细分格与轻微防滑质感） */
function createArenaFloorTexture(renderer) {
  const size = 512;
  const canvas = document.createElement("canvas");
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext("2d");

  // 明亮中灰环氧地坪底色（保证深色碳板车体与彩色矢量箭头高对比度）
  ctx.fillStyle = "#525e70";
  ctx.fillRect(0, 0, size, size);

  // 轻微防滑颗粒噪点（移动时提供清晰速度视觉反馈）
  for (let i = 0; i < 1600; i++) {
    const x = (i * 197) % size;
    const y = (i * 353) % size;
    ctx.fillStyle = i % 2 === 0 ? "rgba(255,255,255,0.035)" : "rgba(15,23,42,0.05)";
    ctx.fillRect(x, y, 2, 2);
  }

  // 0.2m 细分参考线（5×5）
  ctx.strokeStyle = "rgba(226, 232, 240, 0.16)";
  ctx.lineWidth = 1.5;
  const step = size / 5;
  for (let i = 1; i < 5; i++) {
    const p = Math.round(i * step) + 0.5;
    ctx.beginPath();
    ctx.moveTo(p, 0);
    ctx.lineTo(p, size);
    ctx.stroke();

    ctx.beginPath();
    ctx.moveTo(0, p);
    ctx.lineTo(size, p);
    ctx.stroke();
  }

  // 1.0m 主地坪拼缝线
  ctx.strokeStyle = "rgba(241, 245, 249, 0.42)";
  ctx.lineWidth = 3;
  ctx.strokeRect(1.5, 1.5, size - 3, size - 3);

  // 交叉点微十字标
  ctx.strokeStyle = "rgba(255, 255, 255, 0.55)";
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(0, 0); ctx.lineTo(14, 0);
  ctx.moveTo(0, 0); ctx.lineTo(0, 14);
  ctx.stroke();

  const tex = new THREE.CanvasTexture(canvas);
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(14, 10); // 14m × 10m -> 每格严格 1m × 1m
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = Math.min(16, renderer.capabilities.getMaxAnisotropy());
  return tex;
}

/** 创建贴地标线矩形框 */
function createFloorRect(width, depth, lineW, color, opacity = 0.85) {
  const g = new THREE.Group();
  const mat = new THREE.MeshBasicMaterial({
    color,
    transparent: opacity < 1,
    opacity,
    side: THREE.DoubleSide,
  });
  const top = new THREE.Mesh(new THREE.PlaneGeometry(width, lineW), mat);
  top.rotation.x = -Math.PI * 0.5;
  top.position.set(0, 0.002, -depth * 0.5);

  const bot = top.clone();
  bot.position.z = depth * 0.5;

  const left = new THREE.Mesh(new THREE.PlaneGeometry(lineW, depth), mat);
  left.rotation.x = -Math.PI * 0.5;
  left.position.set(-width * 0.5, 0.002, 0);

  const right = left.clone();
  right.position.x = width * 0.5;

  g.add(top, bot, left, right);
  return g;
}

/** 构建完整的 RM 14m × 10m 室内赛场 */
export function buildRoboMasterArena(renderer) {
  const arena = new THREE.Group();
  arena.name = "rm_arena";

  const arenaW = 14.0; // X 方向长度
  const arenaD = 10.0; // Z 方向宽度

  // 1. 外围缓冲地面（防止远景漏底）
  const outerFloor = new THREE.Mesh(
    new THREE.PlaneGeometry(46, 46),
    new THREE.MeshStandardMaterial({ color: 0x2b3648, roughness: 0.92, metalness: 0.05 })
  );
  outerFloor.rotation.x = -Math.PI * 0.5;
  outerFloor.position.y = -0.005;
  arena.add(outerFloor);

  // 2. 主赛场高清环氧地坪
  const floorTex = createArenaFloorTexture(renderer);
  const mainFloor = new THREE.Mesh(
    new THREE.PlaneGeometry(arenaW, arenaD),
    new THREE.MeshStandardMaterial({
      map: floorTex,
      roughness: 0.72,
      metalness: 0.06,
    })
  );
  mainFloor.rotation.x = -Math.PI * 0.5;
  mainFloor.position.y = 0;
  mainFloor.receiveShadow = true;
  arena.add(mainFloor);

  // 3. 赛场地面标线（外框、中线、中心增益圆环、红蓝区标线）
  arena.add(createFloorRect(arenaW - 0.24, arenaD - 0.24, 0.05, 0xf1f5f9, 0.75));

  // 中线（X = 0）
  const centerLine = new THREE.Mesh(
    new THREE.PlaneGeometry(0.04, arenaD - 0.24),
    new THREE.MeshBasicMaterial({ color: 0xf8fafc, transparent: true, opacity: 0.5 })
  );
  centerLine.rotation.x = -Math.PI * 0.5;
  centerLine.position.y = 0.002;
  arena.add(centerLine);

  // 中心增益区双圆环 (R=1.2m / R=0.5m)
  const ringMat = new THREE.MeshBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.65, side: THREE.DoubleSide });
  const outerRing = new THREE.Mesh(new THREE.RingGeometry(1.16, 1.22, 64), ringMat);
  outerRing.rotation.x = -Math.PI * 0.5;
  outerRing.position.y = 0.0025;
  arena.add(outerRing);

  const innerRing = new THREE.Mesh(
    new THREE.RingGeometry(0.47, 0.50, 48),
    new THREE.MeshBasicMaterial({ color: 0xf8fafc, transparent: true, opacity: 0.45, side: THREE.DoubleSide })
  );
  innerRing.rotation.x = -Math.PI * 0.5;
  innerRing.position.y = 0.0025;
  arena.add(innerRing);

  // 红方出发区 (-X 端) 与 蓝方出发区 (+X 端)
  const redZone = createFloorRect(1.8, 2.6, 0.05, 0xf87171, 0.75);
  redZone.position.set(-arenaW * 0.5 + 1.25, 0, 0);
  arena.add(redZone);

  const blueZone = createFloorRect(1.8, 2.6, 0.05, 0x38bdf8, 0.75);
  blueZone.position.set(arenaW * 0.5 - 1.25, 0, 0);
  arena.add(blueZone);

  // 4. 赛场四周护板围栏 + 顶部金属压条 + 红蓝端发光灯带
  const wallH = 0.28;
  const wallT = 0.08;
  const wallMat = new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.55, metalness: 0.35 });
  const railMat = new THREE.MeshStandardMaterial({ color: 0x94a3b8, roughness: 0.3, metalness: 0.8 });
  const redStripMat = new THREE.MeshStandardMaterial({ color: 0xef4444, emissive: 0xdc2626, emissiveIntensity: 1.1 });
  const blueStripMat = new THREE.MeshStandardMaterial({ color: 0x38bdf8, emissive: 0x0284c7, emissiveIntensity: 1.1 });

  const addWall = (w, d, x, z, stripMat = null) => {
    const wall = new THREE.Mesh(new THREE.BoxGeometry(w, wallH, d), wallMat);
    wall.position.set(x, wallH * 0.5, z);
    wall.castShadow = true;
    wall.receiveShadow = true;
    arena.add(wall);

    const rail = new THREE.Mesh(new THREE.BoxGeometry(w + 0.01, 0.025, d + 0.01), railMat);
    rail.position.set(x, wallH + 0.012, z);
    arena.add(rail);

    if (stripMat) {
      const strip = new THREE.Mesh(new THREE.BoxGeometry(wallT + 0.015, 0.032, Math.max(w, d) * 0.55), stripMat);
      strip.position.set(x, wallH * 0.62, z);
      arena.add(strip);
    }
  };

  addWall(arenaW + wallT * 2, wallT, 0, -arenaD * 0.5 - wallT * 0.5);
  addWall(arenaW + wallT * 2, wallT, 0, arenaD * 0.5 + wallT * 0.5);
  addWall(wallT, arenaD, -arenaW * 0.5 - wallT * 0.5, 0, redStripMat);
  addWall(wallT, arenaD, arenaW * 0.5 + wallT * 0.5, 0, blueStripMat);

  // 5. 四角围栏立柱 + 场地两侧低矮掩体参考块（远离中心测试区，增加运动空间视差感）
  const pillarGeo = new THREE.BoxGeometry(0.16, 0.42, 0.16);
  for (const sx of [-1, 1]) {
    for (const sz of [-1, 1]) {
      const p = new THREE.Mesh(pillarGeo, railMat);
      p.position.set(sx * (arenaW * 0.5 + wallT * 0.5), 0.21, sz * (arenaD * 0.5 + wallT * 0.5));
      arena.add(p);
    }
  }

  const bunkerGeo = new THREE.BoxGeometry(0.65, 0.34, 0.24);
  const bunkerMat = new THREE.MeshStandardMaterial({ color: 0x3b485b, roughness: 0.5, metalness: 0.4 });
  const bunkerPositions = [
    [-3.4, -2.5], [-3.4, 2.5],
    [3.4, -2.5], [3.4, 2.5],
  ];
  for (const [bx, bz] of bunkerPositions) {
    const b = new THREE.Mesh(bunkerGeo, bunkerMat);
    b.position.set(bx, 0.17, bz);
    b.castShadow = true;
    b.receiveShadow = true;
    arena.add(b);

    const bTop = new THREE.Mesh(new THREE.BoxGeometry(0.67, 0.024, 0.26), bx < 0 ? redStripMat : blueStripMat);
    bTop.position.set(bx, 0.35, bz);
    arena.add(bTop);
  }

  return arena;
}
