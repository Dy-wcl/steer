# RM 四舵轮步兵 3D 运动学与实车遥测仿真器

本目录提供与固件 `calculate/dr16_calculate/chassis_control_dr16/chassis_control.c` 严格对齐的 **Three.js 3D 舵轮仿真原型**，完全本地离线运行（无外网 CDN 依赖），可直接迁移进 EmberProbe VS Code Webview。

## 1. 快速启动

在项目根目录运行：

```powershell
node sim/server.js
```

随后在浏览器打开 `http://127.0.0.1:8765` 即可使用：
- **虚拟遥控 / 滑块模式**：拖动 `target_vx / target_vy / target_wz` 滑块、点击快捷动作（如“反向突切(测劣弧)”）或按键盘 `WASD` + `Q/E` 观察 4 组舵轮转向、±90° 劣弧优化反向驱动与 `cos(Δθ)` 余弦降速效果。
- **EmberProbe 实车跟随模式**：烧录最新 `Debug` 固件（已包含 `DTCMRAM` 全局结构 `g_chassis_sim_telemetry`），在 VS Code EmberProbe 连接探针（支持无线 XRDAP）后，切换到 **EmberProbe 实车跟随** 点击开始读取即可同步实车四轮舵角与转速（即使在安全停机档位手转舵轮也会实时同步）。

## 2. SolidWorks + Blender 导出 `.glb` 节点命名约定

将 `舵轮步兵.x_t` 拆分为 9 个部件并在 Blender 设置好局部旋转轴心（Origin）后导出为单个 `.glb`，拖入仿真窗口即可自动绑定：

| 部件用途 | 推荐节点名称 | 父节点 |
| :--- | :--- | :--- |
| 底盘主体 | `chassis_base` | 根节点 |
| 左前舵架 (4号) | `steer_fl` | `chassis_base` |
| 右前舵架 (3号) | `steer_fr` | `chassis_base` |
| 左后舵架 (2号) | `steer_rl` | `chassis_base` |
| 右后舵架 (1号) | `steer_rr` | `chassis_base` |
| 四个驱动轮 | `wheel_fl` / `wheel_fr` / `wheel_rl` / `wheel_rr` | 对应 `steer_*` |

## 3. 嵌入 EmberProbe Webview 接口

前端已内置 `window.addEventListener("message", ...)`，后续合入 EmberProbe 插件源码时直接发送：

```js
panel.webview.postMessage({ type: "telemetry", telemetry });
```

即可无改动复用全部 3D 渲染与运动学正解算代码。
