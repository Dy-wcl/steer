"use strict";
/**
 * @file server.js
 * @brief 零依赖本地开发服务器 + EmberProbe Agent Bridge 只读遥测转发桥接服务。
 *
 * 启动方式：
 *   node sim/server.js
 * 默认监听 http://127.0.0.1:8765
 */

const http = require("http");
const fs = require("fs");
const path = require("path");

const SIM_ROOT = __dirname;
const WORKSPACE_ROOT = path.resolve(__dirname, "..");
const AGENT_CLIENT_PATH = path.join(WORKSPACE_ROOT, ".agents", "skills", "_emberprobe", "agent-client.js");

let agentClient = null;
if (fs.existsSync(AGENT_CLIENT_PATH)) {
  try {
    agentClient = require(AGENT_CLIENT_PATH);
  } catch (_err) {
    agentClient = null;
  }
}

const MIME_TYPES = {
  ".html": "text/html; charset=utf-8",
  ".js": "application/javascript; charset=utf-8",
  ".mjs": "application/javascript; charset=utf-8",
  ".css": "text/css; charset=utf-8",
  ".json": "application/json; charset=utf-8",
  ".glb": "model/gltf-binary",
  ".gltf": "model/gltf+json",
  ".png": "image/png",
  ".svg": "image/svg+xml",
  ".ico": "image/x-icon",
};

function decodeTree(node) {
  if (!node) return null;
  if (Array.isArray(node.members)) {
    const obj = {};
    for (const member of node.members) {
      obj[member.name] = decodeTree(member);
    }
    return obj;
  }
  if (Array.isArray(node.elements)) {
    const arr = [];
    for (const el of node.elements) {
      arr[el.index] = decodeTree(el);
    }
    return arr;
  }
  if ("value" in node) {
    return Number(node.value);
  }
  return null;
}

function sendJson(res, statusCode, payload) {
  const body = JSON.stringify(payload);
  res.writeHead(statusCode, {
    "Content-Type": "application/json; charset=utf-8",
    "Cache-Control": "no-store",
  });
  res.end(body);
}

let probeBusy = false;

async function handleProbeStatus(res) {
  if (!agentClient) {
    sendJson(res, 200, {
      ok: false,
      code: "BRIDGE_SCRIPT_MISSING",
      message: "未找到 .agents/skills/_emberprobe/agent-client.js",
    });
    return;
  }
  try {
    const sampling = await agentClient.call(WORKSPACE_ROOT, "sampling.status", {});
    sendJson(res, 200, { ok: true, sampling });
  } catch (err) {
    sendJson(res, 200, {
      ok: false,
      code: err.code || "BRIDGE_ERROR",
      message: err.message || String(err),
      details: err.details || null,
    });
  }
}

async function handleProbeRead(res) {
  if (!agentClient) {
    sendJson(res, 200, {
      ok: false,
      code: "BRIDGE_SCRIPT_MISSING",
      message: "未找到 EmberProbe Agent Bridge 客户端脚本",
    });
    return;
  }
  if (probeBusy) {
    sendJson(res, 200, { ok: false, busy: true, code: "READ_IN_FLIGHT" });
    return;
  }
  probeBusy = true;
  try {
    const result = await agentClient.call(WORKSPACE_ROOT, "variables.read", {
      variables: [
        { name: "g_chassis_sim_telemetry" },
        { name: "g_gimbal_sim_telemetry" },
      ],
    });
    const entry = result?.values?.g_chassis_sim_telemetry;
    if (!entry || !entry.tree) {
      const varErr = Array.isArray(result?.variableErrors) ? result.variableErrors[0] : null;
      sendJson(res, 200, {
        ok: false,
        code: varErr?.code || "TELEMETRY_UNAVAILABLE",
        message: varErr?.message || "无法解析 g_chassis_sim_telemetry（请确认已编译并烧录最新 Debug 固件）",
        firmwareConsistency: result?.firmwareConsistency || "unknown",
      });
      return;
    }
    const telemetry = decodeTree(entry.tree);
    const gimbalEntry = result?.values?.g_gimbal_sim_telemetry;
    if (gimbalEntry && gimbalEntry.tree) {
      const gimbal = decodeTree(gimbalEntry.tree);
      telemetry.gimbal_yaw_deg = gimbal.yaw_deg ?? 0;
      telemetry.gimbal_pitch_deg = gimbal.pitch_deg ?? 0;
      telemetry.gimbal_online_mask = gimbal.online_mask ?? 0;
    }
    sendJson(res, 200, {
      ok: true,
      timestamp: result.timestamp || Date.now(),
      firmwareConsistency: result.firmwareConsistency || "unknown",
      source: result.source || "emberprobe",
      telemetry,
    });
  } catch (err) {
    sendJson(res, 200, {
      ok: false,
      code: err.code || "PROBE_READ_FAILED",
      message: err.message || String(err),
      details: err.details || null,
    });
  } finally {
    probeBusy = false;
  }
}

function serveStatic(reqPath, res) {
  const cleanPath = reqPath === "/" ? "/index.html" : reqPath;
  const resolved = path.resolve(SIM_ROOT, "." + decodeURIComponent(cleanPath));
  if (!resolved.startsWith(SIM_ROOT + path.sep) && resolved !== SIM_ROOT) {
    res.writeHead(403, { "Content-Type": "text/plain; charset=utf-8" });
    res.end("Forbidden");
    return;
  }
  fs.stat(resolved, (err, stat) => {
    if (err || !stat.isFile()) {
      res.writeHead(404, { "Content-Type": "text/plain; charset=utf-8" });
      res.end("Not Found");
      return;
    }
    const ext = path.extname(resolved).toLowerCase();
    res.writeHead(200, {
      "Content-Type": MIME_TYPES[ext] || "application/octet-stream",
      "Cache-Control": "no-cache",
    });
    fs.createReadStream(resolved).pipe(res);
  });
}

const port = Number(process.env.PORT) || 8765;
const host = process.env.HOST || "127.0.0.1";

const server = http.createServer((req, res) => {
  const url = new URL(req.url || "/", `http://${host}:${port}`);
  if (url.pathname === "/api/probe/status" && req.method === "GET") {
    handleProbeStatus(res);
    return;
  }
  if (url.pathname === "/api/probe/read" && req.method === "GET") {
    handleProbeRead(res);
    return;
  }
  serveStatic(url.pathname, res);
});

server.listen(port, host, () => {
  process.stdout.write(`RM 3D Swerve Simulator running at http://${host}:${port}\n`);
});
