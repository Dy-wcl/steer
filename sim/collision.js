/**
 * @file collision.js
 * @brief 基于赛场 3D 网格真实墙体/障碍物面的 2D 圆形碰撞检测与贴墙滑动解算器。
 *
 * 从加载的 RMUL2027 3V3 / 1V1 .glb（或程序化场地）中自动提取所有高度落在底盘碰撞带
 * (y ∈ [0.045m, 0.36m]) 内的墙体/障碍物侧面线段，支持防穿模子步进与平滑贴墙滑动。
 */

import * as THREE from "three";

const _vA = new THREE.Vector3();
const _vB = new THREE.Vector3();
const _vC = new THREE.Vector3();
const _e1 = new THREE.Vector3();
const _e2 = new THREE.Vector3();
const _norm = new THREE.Vector3();

export class ArenaCollider {
  constructor(robotRadiusM = 0.265) {
    this.robotRadius = robotRadiusM;
    this.segments = []; // { x1, z1, x2, z2, minX, maxX, minZ, maxZ }
    this.bounds = null; // 可选外框安全限制
  }

  /** 从 Three.js 场地根节点提取所有精确墙体与障碍物碰撞线段 */
  buildFromObject(rootObj, outerBounds = null) {
    this.segments = [];
    this.bounds = outerBounds;
    if (!rootObj) return 0;

    rootObj.updateMatrixWorld(true);
    const seen = new Set();

    const addSeg = (x1, z1, x2, z2) => {
      const lenSq = (x2 - x1) * (x2 - x1) + (z2 - z1) * (z2 - z1);
      if (lenSq < 1e-6) return; // 忽略垂直投影退化为点的竖直边
      const k1 = `${Math.round(x1 * 1000)},${Math.round(z1 * 1000)}`;
      const k2 = `${Math.round(x2 * 1000)},${Math.round(z2 * 1000)}`;
      const key = k1 < k2 ? `${k1}|${k2}` : `${k2}|${k1}`;
      if (seen.has(key)) return;
      seen.add(key);
      this.segments.push({
        x1, z1, x2, z2,
        minX: Math.min(x1, x2),
        maxX: Math.max(x1, x2),
        minZ: Math.min(z1, z2),
        maxZ: Math.max(z1, z2),
      });
    };

    rootObj.traverse((obj) => {
      if (!obj.isMesh || !obj.geometry) return;
      const pos = obj.geometry.attributes?.position;
      if (!pos) return;
      const idx = obj.geometry.index;
      const matW = obj.matrixWorld;
      const triCount = idx ? Math.floor(idx.count / 3) : Math.floor(pos.count / 3);

      for (let t = 0; t < triCount; t++) {
        const i0 = idx ? idx.getX(t * 3) : t * 3;
        const i1 = idx ? idx.getX(t * 3 + 1) : t * 3 + 1;
        const i2 = idx ? idx.getX(t * 3 + 2) : t * 3 + 2;

        _vA.fromBufferAttribute(pos, i0).applyMatrix4(matW);
        _vB.fromBufferAttribute(pos, i1).applyMatrix4(matW);
        _vC.fromBufferAttribute(pos, i2).applyMatrix4(matW);

        const maxY = Math.max(_vA.y, _vB.y, _vC.y);
        const minY = Math.min(_vA.y, _vB.y, _vC.y);

        // 严格剔除地板/地贴 (maxY <= 0.04m) 及高于车体的顶部面 (minY >= 0.36m)
        if (maxY <= 0.04 || minY >= 0.36) continue;

        // 剔除几乎水平的顶面/底面，只保留墙体/障碍物的竖直或倾斜侧面
        _e1.subVectors(_vB, _vA);
        _e2.subVectors(_vC, _vA);
        _norm.crossVectors(_e1, _e2);
        const normLen = _norm.length();
        if (normLen < 1e-8) continue;
        if (Math.abs(_norm.y / normLen) > 0.78) continue;

        addSeg(_vA.x, _vA.z, _vB.x, _vB.z);
        addSeg(_vB.x, _vB.z, _vC.x, _vC.z);
        addSeg(_vC.x, _vC.z, _vA.x, _vA.z);
      }
    });

    return this.segments.length;
  }

  /**
   * 将机器人从 (prevX, prevZ) 移动到目标 (targetX, targetZ)，执行防穿模子步进与多轮贴墙滑动推离。
   * 返回修正后的 { x, z, hit }（Three.js XZ 平面坐标）。
   */
  resolveMove(prevX, prevZ, targetX, targetZ) {
    const r = this.robotRadius;
    const dx = targetX - prevX;
    const dz = targetZ - prevZ;
    const dist = Math.hypot(dx, dz);
    const steps = Math.max(1, Math.ceil(dist / 0.04));

    let x = prevX;
    let z = prevZ;
    let hit = false;

    for (let s = 1; s <= steps; s++) {
      x += dx / steps;
      z += dz / steps;

      // 外围边界兜底夹紧
      if (this.bounds) {
        if (x < this.bounds.minX + r) { x = this.bounds.minX + r; hit = true; }
        if (x > this.bounds.maxX - r) { x = this.bounds.maxX - r; hit = true; }
        if (z < this.bounds.minZ + r) { z = this.bounds.minZ + r; hit = true; }
        if (z > this.bounds.maxZ - r) { z = this.bounds.maxZ - r; hit = true; }
      }

      // 4 轮迭代解算墙角与多障碍物同时接触
      for (let iter = 0; iter < 4; iter++) {
        let movedInIter = false;
        for (let i = 0; i < this.segments.length; i++) {
          const seg = this.segments[i];
          if (x + r < seg.minX || x - r > seg.maxX || z + r < seg.minZ || z - r > seg.maxZ) {
            continue;
          }
          const sx = seg.x2 - seg.x1;
          const sz = seg.z2 - seg.z1;
          const segLenSq = sx * sx + sz * sz;
          let t = ((x - seg.x1) * sx + (z - seg.z1) * sz) / segLenSq;
          if (t < 0) t = 0;
          else if (t > 1) t = 1;

          const qx = seg.x1 + t * sx;
          const qz = seg.z1 + t * sz;
          const ox = x - qx;
          const oz = z - qz;
          const dSq = ox * ox + oz * oz;

          if (dSq < r * r) {
            hit = true;
            movedInIter = true;
            if (dSq > 1e-10) {
              const d = Math.sqrt(dSq);
              const push = r - d;
              x += (ox / d) * push;
              z += (oz / d) * push;
            } else {
              // 圆心恰好落在线段上时，沿法线方向推离
              const len = Math.sqrt(segLenSq) || 1;
              x += (-sz / len) * 0.01;
              z += (sx / len) * 0.01;
            }
          }
        }
        if (!movedInIter) break;
      }
    }

    return { x, z, hit };
  }
}
