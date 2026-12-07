/**
 * @file swerve_kinematics.js
 * @brief 四轮组舵轮底盘运动学逆解、±90° 劣弧优化、cos(Δθ) 投影降速、电机响应模拟与正解里程计。
 *
 * 与固件 calculate/dr16_calculate/chassis_control_dr16/chassis_control.c 保持严格一致：
 *   - 统一底盘坐标系：+X 正前(0°)，+Y 正左(90°)，+Z 正上，+wz 从上往下看顺时针旋转
 *   - 轮位顺序：[FL, FR, RL, RR] = [4号, 3号, 2号, 1号]
 */

export const DEG_PER_RAD = 57.29577951308232;
export const RAD_PER_DEG = 0.017453292519943295;

export const CHASSIS_WHEEL_COUNT = 4;
export const CHASSIS_WHEELBASE_M = 0.317;
export const CHASSIS_TRACK_WIDTH_M = 0.317;

export const CHASSIS_NORMAL_LINEAR_MAX_RPM = 3000.0;
export const CHASSIS_NORMAL_WZ_MAX_RPM = 3000.0;
export const CHASSIS_SMALL_GYRO_LINEAR_MAX_RPM = 5000.0;
export const CHASSIS_SMALL_GYRO_WZ_RPM = 3000.0;
export const CHASSIS_DRIVE_MAX_RPM = 8000.0;

export const CHASSIS_CMD_DEADZONE_RPM = 20.0;
export const CHASSIS_WHEEL_SPEED_DEADZONE_RPM = 20.0;

export const DJ_MOTOR_M3508_REDUCTION_RATIO = 3591.0 / 187.0;
export const DEFAULT_WHEEL_RADIUS_M = 0.055;

export const WHEEL_META = [
  { index: 0, key: "fl", label: "FL 左前", motorId: 4, x: +CHASSIS_WHEELBASE_M * 0.5, y: +CHASSIS_TRACK_WIDTH_M * 0.5, zeroEnc: 4056, driveReversed: false, steerReversed: true },
  { index: 1, key: "fr", label: "FR 右前", motorId: 3, x: +CHASSIS_WHEELBASE_M * 0.5, y: -CHASSIS_TRACK_WIDTH_M * 0.5, zeroEnc: 6820, driveReversed: true, steerReversed: true },
  { index: 2, key: "rl", label: "RL 左后", motorId: 2, x: -CHASSIS_WHEELBASE_M * 0.5, y: +CHASSIS_TRACK_WIDTH_M * 0.5, zeroEnc: 4007, driveReversed: false, steerReversed: true },
  { index: 3, key: "rr", label: "RR 右后", motorId: 1, x: -CHASSIS_WHEELBASE_M * 0.5, y: -CHASSIS_TRACK_WIDTH_M * 0.5, zeroEnc: 7461, driveReversed: false, steerReversed: true },
];

/** 将任意有限角度归一化到严格左闭右开区间 [0, 360)°（对应 chassis_wrap_deg_360） */
export function wrapDeg360(deg) {
  if (!Number.isFinite(deg)) return 0.0;
  let wrapped = deg % 360.0;
  if (wrapped < 0.0) wrapped += 360.0;
  if (wrapped >= 360.0) wrapped = 0.0;
  return wrapped;
}

/** 最短环路误差 sp - fb，范围 [-range/2, +range/2]（对应 component/comp_utils.c::circle_error） */
export function circleError(sp, fb, range = 360.0) {
  let error = sp - fb;
  if (range > 0.0) {
    const half = range * 0.5;
    if (error > half) error -= range;
    else if (error < -half) error += range;
  }
  return error;
}

/** 将 M3508 转子 RPM 换算为轮缘线速度 (m/s) */
export function rotorRpmToWheelLinearMps(rotorRpm, wheelRadiusM = DEFAULT_WHEEL_RADIUS_M) {
  const wheelRps = rotorRpm / (60.0 * DJ_MOTOR_M3508_REDUCTION_RATIO);
  return wheelRps * 2.0 * Math.PI * wheelRadiusM;
}

/** 将 M3508 转子 RPM 换算为轮子输出轴角速度 (rad/s) */
export function rotorRpmToWheelRadPerSec(rotorRpm) {
  return (rotorRpm / (60.0 * DJ_MOTOR_M3508_REDUCTION_RATIO)) * 2.0 * Math.PI;
}

export class SwerveSimulatorCore {
  constructor() {
    this.reset();
  }

  reset() {
    this.worldX = 0.0;
    this.worldY = 0.0;
    this.worldYawRad = 0.0; // 绕 +Z 逆时针弧度（0 朝 +X）
    this.bodyVxMps = 0.0;
    this.bodyVyMps = 0.0;
    this.bodyWzCwRadS = 0.0;
    this.gimbalYawDeg = 0.0;
    this.gimbalPitchDeg = 0.0;
    this.gimbalOnlineMask = 0;

    this.command = { vx: 0.0, vy: 0.0, wz: 0.0 };
    this.modules = WHEEL_META.map((meta) => ({
      index: meta.index,
      key: meta.key,
      label: meta.label,
      motorId: meta.motorId,
      zeroEnc: meta.zeroEnc,
      steerEncoderRaw: meta.zeroEnc,
      kinematicAngleDeg: 0.0,
      kinematicSpeedRpm: 0.0,
      targetAngleDeg: 0.0,
      currentAngleDeg: 0.0,
      angleErrorDeg: 0.0,
      cosScale: 1.0,
      targetSpeedRpm: 0.0,
      actualSpeedRpm: 0.0,
      reversedDrive: false,
      wheelRollRad: 0.0,
      steerOnline: true,
      driveOnline: true,
    }));
  }

  resetPose() {
    this.worldX = 0.0;
    this.worldY = 0.0;
    this.worldYawRad = 0.0;
  }

  /**
   * 执行与固件 chassis_swerve_solve_and_apply 完全一致的舵轮解算，并推进虚拟电机动力学与里程计。
   */
  stepVirtual(dt, rawCmd, opts = {}) {
    const {
      enableMinorArc = true,
      enableCosScale = true,
      steerResponseScale = 1.0,
      driveSpeedScale = 1.0,
      enableGroundMove = false,
      worldCentricTranslation = false,
      wheelRadiusM = DEFAULT_WHEEL_RADIUS_M,
      commandLimit = CHASSIS_DRIVE_MAX_RPM,
      stopped = false,
    } = opts;

    const clampedDt = Math.min(Math.max(dt, 0.0), 0.05);

    if (stopped) {
      this.command = { vx: 0.0, vy: 0.0, wz: 0.0 };
      for (const m of this.modules) {
        m.kinematicSpeedRpm = 0.0;
        m.targetSpeedRpm = 0.0;
        m.angleErrorDeg = 0.0;
        m.cosScale = 1.0;
        m.reversedDrive = false;
        const alphaDrive = 1.0 - Math.exp(-clampedDt / 0.03);
        m.actualSpeedRpm += (0.0 - m.actualSpeedRpm) * alphaDrive;
        if (Math.abs(m.actualSpeedRpm) < 0.5) m.actualSpeedRpm = 0.0;
        m.wheelRollRad += rotorRpmToWheelRadPerSec(m.actualSpeedRpm) * clampedDt;
      }
      this._stepOdometry(clampedDt, wheelRadiusM, enableGroundMove, null);
      return;
    }

    // 小陀螺可选：将遥控器平移向量视为场地/云台系速度，投影回旋转中的底盘系
    let inVx = Number(rawCmd.vx) || 0.0;
    let inVy = Number(rawCmd.vy) || 0.0;
    let inWz = Number(rawCmd.wz) || 0.0;

    if (worldCentricTranslation) {
      const c = Math.cos(this.worldYawRad);
      const s = Math.sin(this.worldYawRad);
      const bodyVx = inVx * c + inVy * s;
      const bodyVy = -inVx * s + inVy * c;
      inVx = bodyVx;
      inVy = bodyVy;
    }

    let vx = Math.abs(inVx) < CHASSIS_CMD_DEADZONE_RPM ? 0.0 : inVx;
    let vy = Math.abs(inVy) < CHASSIS_CMD_DEADZONE_RPM ? 0.0 : inVy;
    let wz = Math.abs(inWz) < CHASSIS_CMD_DEADZONE_RPM ? 0.0 : inWz;
    this.command = { vx, vy, wz };

    const halfL = CHASSIS_WHEELBASE_M * 0.5;
    const halfW = CHASSIS_TRACK_WIDTH_M * 0.5;
    const radius = Math.hypot(halfL, halfW);
    const rxNorm = halfL / radius;
    const ryNorm = halfW / radius;
    const rx = [rxNorm, rxNorm, -rxNorm, -rxNorm];
    const ry = [ryNorm, -ryNorm, ryNorm, -ryNorm];

    const wheelVx = new Array(CHASSIS_WHEEL_COUNT);
    const wheelVy = new Array(CHASSIS_WHEEL_COUNT);
    const rawSpeed = new Array(CHASSIS_WHEEL_COUNT);
    let maxSpeed = 0.0;

    for (let i = 0; i < CHASSIS_WHEEL_COUNT; i++) {
      wheelVx[i] = vx + wz * ry[i];
      wheelVy[i] = vy - wz * rx[i];
      rawSpeed[i] = Math.hypot(wheelVx[i], wheelVy[i]);
      if (rawSpeed[i] > maxSpeed) maxSpeed = rawSpeed[i];
    }

    const speedLimit = commandLimit > 0.0 ? commandLimit : CHASSIS_DRIVE_MAX_RPM;
    if (maxSpeed > speedLimit) {
      const scale = speedLimit / maxSpeed;
      for (let i = 0; i < CHASSIS_WHEEL_COUNT; i++) {
        rawSpeed[i] *= scale;
      }
    }

    for (let i = 0; i < CHASSIS_WHEEL_COUNT; i++) {
      const m = this.modules[i];
      const curWheelDeg = wrapDeg360(m.currentAngleDeg);

      let targetWheelDeg;
      let deltaDeg;
      let driveRpm;
      let cosScale = 1.0;
      let reversed = false;

      if (rawSpeed[i] < CHASSIS_WHEEL_SPEED_DEADZONE_RPM) {
        targetWheelDeg = wrapDeg360(m.targetAngleDeg);
        deltaDeg = circleError(targetWheelDeg, curWheelDeg, 360.0);
        driveRpm = 0.0;
        m.kinematicSpeedRpm = 0.0;
      } else {
        const rawDesiredDeg = wrapDeg360(Math.atan2(wheelVy[i], wheelVx[i]) * DEG_PER_RAD);
        m.kinematicAngleDeg = rawDesiredDeg;
        m.kinematicSpeedRpm = rawSpeed[i];

        let desiredDeg = rawDesiredDeg;
        deltaDeg = circleError(desiredDeg, curWheelDeg, 360.0);
        driveRpm = rawSpeed[i];

        if (enableMinorArc) {
          if (deltaDeg > 90.0) {
            desiredDeg = wrapDeg360(desiredDeg - 180.0);
            deltaDeg -= 180.0;
            driveRpm = -driveRpm;
            reversed = true;
          } else if (deltaDeg < -90.0) {
            desiredDeg = wrapDeg360(desiredDeg + 180.0);
            deltaDeg += 180.0;
            driveRpm = -driveRpm;
            reversed = true;
          }
        }

        if (enableCosScale) {
          cosScale = Math.cos(deltaDeg * RAD_PER_DEG);
          if (cosScale < 0.0) cosScale = 0.0;
          driveRpm *= cosScale;
        }
        targetWheelDeg = desiredDeg;
      }

      m.targetAngleDeg = targetWheelDeg;
      m.angleErrorDeg = deltaDeg;
      m.cosScale = cosScale;
      m.targetSpeedRpm = driveRpm;
      m.reversedDrive = reversed;
      m.steerOnline = true;
      m.driveOnline = true;

      // 虚拟模式同步推算对应的 GM6020 原始编码器值（与固件 reversed=true 及零点一致）
      const deltaEnc = Math.round((m.currentAngleDeg / 360.0) * 8192);
      const rawEnc = WHEEL_META[i].steerReversed
        ? (WHEEL_META[i].zeroEnc - deltaEnc)
        : (WHEEL_META[i].zeroEnc + deltaEnc);
      m.steerEncoderRaw = ((rawEnc % 8192) + 8192) % 8192;

      // 模拟 GM6020 外环位置 PID (Kp=6 deg->RPM, 限幅 300 RPM = 1800 deg/s)
      if (steerResponseScale >= 9.9) {
        m.currentAngleDeg = targetWheelDeg;
      } else {
        const err = circleError(targetWheelDeg, m.currentAngleDeg, 360.0);
        if (Math.abs(err) <= 0.05) {
          m.currentAngleDeg = targetWheelDeg;
        } else {
          const maxSteerRpm = 300.0 * Math.max(0.1, steerResponseScale);
          const kpDegToRpm = 6.0 * Math.max(0.2, steerResponseScale);
          const cmdSteerRpm = Math.max(-maxSteerRpm, Math.min(maxSteerRpm, err * kpDegToRpm));
          const stepDeg = cmdSteerRpm * 6.0 * clampedDt; // 1 RPM = 6 deg/s
          if (Math.abs(stepDeg) >= Math.abs(err)) {
            m.currentAngleDeg = targetWheelDeg;
          } else {
            m.currentAngleDeg = wrapDeg360(m.currentAngleDeg + stepDeg);
          }
        }
      }

      // 模拟 M3508 速度闭环一阶惯性 (时间常数 ~25ms)
      const alphaDrive = 1.0 - Math.exp(-clampedDt / 0.025);
      m.actualSpeedRpm += (m.targetSpeedRpm - m.actualSpeedRpm) * alphaDrive;
      if (Math.abs(m.actualSpeedRpm) < 0.5 && Math.abs(m.targetSpeedRpm) < 0.5) {
        m.actualSpeedRpm = 0.0;
      }
      m.wheelRollRad += rotorRpmToWheelRadPerSec(m.actualSpeedRpm * driveSpeedScale) * clampedDt;
    }

    this._stepOdometry(clampedDt, wheelRadiusM, enableGroundMove, null, driveSpeedScale);
  }

  /**
   * 应用来自 EmberProbe 实时采样的 g_chassis_sim_telemetry 数据快照。
   */
  stepFromTelemetry(snap, dt, opts = {}) {
    const {
      enableGroundMove = false,
      wheelRadiusM = DEFAULT_WHEEL_RADIUS_M,
      preferKinematicWhenOffline = true,
    } = opts;
    const clampedDt = Math.min(Math.max(dt, 0.0), 0.1);

    this.command = {
      vx: Number(snap.cmd_vx) || 0.0,
      vy: Number(snap.cmd_vy) || 0.0,
      wz: Number(snap.cmd_wz) || 0.0,
    };

    const steerMask = Number(snap.steer_online_mask) || 0;
    const driveMask = Number(snap.drive_online_mask) || 0;
    this.gimbalOnlineMask = Number(snap.gimbal_online_mask) || 0;
    this.gimbalYawDeg = wrapDeg360(Number(snap.gimbal_yaw_deg) || 0.0);
    this.gimbalPitchDeg = wrapDeg360(Number(snap.gimbal_pitch_deg) || 0.0);

    for (let i = 0; i < CHASSIS_WHEEL_COUNT; i++) {
      const m = this.modules[i];
      const steerOnline = (steerMask & (1 << i)) !== 0;
      const driveOnline = (driveMask & (1 << i)) !== 0;
      m.steerOnline = steerOnline;
      m.driveOnline = driveOnline;
      if (snap.steer_encoder_raw && snap.steer_encoder_raw[i] !== undefined) {
        m.steerEncoderRaw = Number(snap.steer_encoder_raw[i]) || 0;
      }

      const kinDeg = wrapDeg360(Number(snap.kinematic_angle_deg?.[i]) || 0.0);
      const kinRpm = Number(snap.kinematic_speed_rpm?.[i]) || 0.0;
      m.kinematicAngleDeg = kinDeg;
      m.kinematicSpeedRpm = kinRpm;

      if (steerOnline || !preferKinematicWhenOffline) {
        m.targetAngleDeg = wrapDeg360(Number(snap.target_angle_deg?.[i]) || 0.0);
        m.currentAngleDeg = wrapDeg360(Number(snap.current_angle_deg?.[i]) || 0.0);
        m.angleErrorDeg = Number(snap.angle_error_deg?.[i]) || 0.0;
        m.targetSpeedRpm = Number(snap.target_speed_rpm?.[i]) || 0.0;
      } else {
        // 主板单板调试（未挂 CAN 电机）时自动回退展示运动学解算结果
        m.targetAngleDeg = kinDeg;
        m.currentAngleDeg = kinDeg;
        m.angleErrorDeg = 0.0;
        m.targetSpeedRpm = kinRpm;
      }

      if (driveOnline) {
        m.actualSpeedRpm = Number(snap.actual_speed_rpm?.[i]) || 0.0;
      } else if (!steerOnline && preferKinematicWhenOffline) {
        m.actualSpeedRpm = kinRpm;
      } else {
        m.actualSpeedRpm = m.targetSpeedRpm;
      }

      const rawDiff = Math.abs(circleError(m.targetAngleDeg, m.kinematicAngleDeg, 360.0));
      m.reversedDrive = kinRpm >= CHASSIS_WHEEL_SPEED_DEADZONE_RPM && rawDiff > 90.0;
      m.cosScale = Math.max(0.0, Math.cos(m.angleErrorDeg * RAD_PER_DEG));
      m.wheelRollRad += rotorRpmToWheelRadPerSec(m.actualSpeedRpm) * clampedDt;
    }

    const imuYawRad = snap.imu_online ? (Number(snap.imu_yaw_deg) || 0.0) * RAD_PER_DEG : null;
    this._stepOdometry(clampedDt, wheelRadiusM, enableGroundMove, imuYawRad);
  }

  /** 四轮舵轮最小二乘运动学正解算与平面里程计积分 */
  _stepOdometry(dt, wheelRadiusM, enableGroundMove, imuYawRad, driveSpeedScale = 1.0) {
    let sumVx = 0.0;
    let sumVy = 0.0;
    let sumTorque = 0.0;
    let sumR2 = 0.0;

    for (let i = 0; i < CHASSIS_WHEEL_COUNT; i++) {
      const m = this.modules[i];
      const meta = WHEEL_META[i];
      const speedMps = rotorRpmToWheelLinearMps(m.actualSpeedRpm * driveSpeedScale, wheelRadiusM);
      const rad = m.currentAngleDeg * RAD_PER_DEG;
      const vix = speedMps * Math.cos(rad);
      const viy = speedMps * Math.sin(rad);

      sumVx += vix;
      sumVy += viy;
      // 绕 +Z 逆时针角速度 omega_ccw: v_ix = Vx - omega_ccw * r_y, v_iy = Vy + omega_ccw * r_x
      sumTorque += meta.x * viy - meta.y * vix;
      sumR2 += meta.x * meta.x + meta.y * meta.y;
    }

    const vxMps = 0.25 * sumVx;
    const vyMps = 0.25 * sumVy;
    const omegaCcwRadS = sumR2 > 1e-6 ? sumTorque / sumR2 : 0.0;

    this.bodyVxMps = vxMps;
    this.bodyVyMps = vyMps;
    this.bodyWzCwRadS = -omegaCcwRadS;

    if (!enableGroundMove) return;

    if (imuYawRad !== null && Number.isFinite(imuYawRad)) {
      this.worldYawRad = imuYawRad;
    } else {
      this.worldYawRad += omegaCcwRadS * dt;
    }

    const cosYaw = Math.cos(this.worldYawRad);
    const sinYaw = Math.sin(this.worldYawRad);
    this.worldX += (vxMps * cosYaw - vyMps * sinYaw) * dt;
    this.worldY += (vxMps * sinYaw + vyMps * cosYaw) * dt;
  }
}
