"use strict";

const fps = document.querySelector("#fps");
const toggle = document.querySelector("#toggle");
const badge = document.querySelector("#connection");
const spec = document.querySelector("#device-spec");
const notice = document.querySelector("#notice");
const views = document.querySelector(".views");
const panels = [document.querySelector("#rgb"), document.querySelector("#depth")];
const contexts = panels.map(panel => panel.getContext("2d", { alpha: false }));
const observed = document.querySelector("#observed");
const offset = document.querySelector("#offset");
const coverage = document.querySelector("#coverage");
const tagStatus = document.querySelector("#tag-status");
const tagDistance = document.querySelector("#tag-distance");
const robotBadge = document.querySelector("#robot-connection");
const robotAddress = document.querySelector("#robot-address");
const robotNotice = document.querySelector("#robot-notice");
const robotMode = document.querySelector("#robot-mode");
const robotSafety = document.querySelector("#robot-safety");
const robotOperation = document.querySelector("#robot-operation");
const robotRuntime = document.querySelector("#robot-runtime");
const robotJoints = [...document.querySelectorAll("#joints dd")];
const robotTcp = [...document.querySelectorAll("#tcp dd")];
const do00 = document.querySelector("#do00");
const phases = {
  starting: "正在连接",
  live: "实时预览",
  stopping: "正在停止",
  paused: "预览已停止",
  error: "相机不可用",
  offline: "服务未连接",
};
const placeholders = {
  stopping: "正在释放相机",
  paused: "预览已停止",
  error: "相机不可用",
  offline: "等待本地服务",
};
const pause = ms => new Promise(resolve => setTimeout(resolve, ms));

let phase = "starting";
let sequence = 0;
let generation = 0;
let pending = false;
let supported = "";

const tagLabels = { missing: "未识别", rgb: "已识别 · 深度不可用", depth: "已识别", multiple: "画面中有多个 ID 0" };
const robotLabels = {
  Normal: "正常", ReducedMode: "降速", ProtectiveStop: "保护性停止",
  SafeguardStop: "安全停止", RobotEmergencyStop: "机械臂急停",
  SystemEmergencyStop: "系统急停", Fault: "故障", Violation: "安全限位触发",
  Manual: "手动", Automatic: "自动", Local: "本地", Link: "联动",
  PowerOff: "未上电", Idle: "空闲", Stopped: "已停止",
  Running: "运行中", Paused: "已暂停", Pausing: "正在暂停",
};

function showNotice(message) {
  if (notice.textContent !== message) notice.textContent = message;
  notice.hidden = !message;
}

function clearImages() {
  views.classList.remove("has-frame");
  observed.textContent = offset.textContent = coverage.textContent = "—";
  tagStatus.textContent = "等待画面";
  tagStatus.dataset.state = "idle";
  tagDistance.textContent = "";
}

function showState(state) {
  if (phase !== state.phase) {
    phase = state.phase;
    if (phase !== "live") clearImages();
  }

  if (badge.dataset.phase !== phase) {
    badge.dataset.phase = phase;
    badge.textContent = phases[phase];
    const message = placeholders[phase];
    const messages = views.querySelectorAll(".placeholder");
    messages[0].textContent = message || "等待彩色图像";
    messages[1].textContent = message || "等待深度图像";
  }

  const choices = state.rates?.join(",") || "";
  if (choices && choices !== supported) {
    supported = choices;
    fps.replaceChildren(...state.rates.map(rate => new Option(`${rate} FPS`, String(rate))));
  }
  if (state.fps) fps.value = String(state.fps);
  if (state.width && state.height) {
    spec.textContent = `${state.width} × ${state.height}${state.usb ? ` · USB ${state.usb}` : ""}`;
  }
  toggle.textContent = phase === "live" || phase === "starting" ? "停止预览" : "开始预览";
  toggle.disabled = pending || !["live", "paused", "error"].includes(phase);
  fps.disabled = pending || !supported || !["live", "paused"].includes(phase);

  if (phase === "error") {
    showNotice(`请检查 D405 的 USB 连接，并关闭正在占用相机的程序，再点击开始预览。${state.error ? ` ${state.error}` : ""}`);
  } else if (phase === "offline") {
    showNotice("无法连接本地预览服务。请确认 D405 预览程序正在运行。");
  } else {
    showNotice("");
  }
}

async function pollStatus() {
  for (;;) {
    const revision = generation;
    if (!pending) {
      try {
        const response = await fetch("/api/status", { signal: AbortSignal.timeout(2500) });
        if (!response.ok) throw new Error("Status request failed");
        const state = await response.json();
        if (!pending && generation === revision) showState(state);
      } catch {
        if (!pending && generation === revision) {
          sequence = 0;
          showState({ phase: "offline" });
        }
      }
    }
    await pause(500);
  }
}

async function displayFrame(response, revision) {
  const bitmap = await createImageBitmap(await response.blob());
  try {
    if (generation !== revision || pending || phase !== "live") return;
    const width = bitmap.width / 2;
    const height = bitmap.height;
    contexts.forEach((context, index) => {
      context.drawImage(bitmap, index * width, 0, width, height, 0, 0, panels[index].width, panels[index].height);
    });
    views.classList.add("has-frame");
    observed.textContent = response.headers.get("X-Observed-FPS") || "—";
    offset.textContent = response.headers.get("X-Pair-Offset-MS") || "—";
    coverage.textContent = (100 * Number(response.headers.get("X-Depth-Coverage"))).toFixed(1);
    const tag = response.headers.get("X-Tag-State");
    const distance = response.headers.get("X-Tag-Z-MM");
    tagStatus.dataset.state = tag || "idle";
    tagStatus.textContent = tagLabels[tag] || "等待画面";
    tagDistance.textContent = distance ? `${distance} mm` : "";
    sequence = Number(response.headers.get("X-Frame-Sequence"));
  } finally {
    bitmap.close();
  }
}

async function pollFrames() {
  for (;;) {
    if (pending || phase !== "live" || document.hidden) {
      await pause(120);
      continue;
    }
    const revision = generation;
    try {
      const response = await fetch(`/api/frame?after=${sequence}`, { signal: AbortSignal.timeout(2500) });
      if (response.status === 204) {
        if (generation === revision) sequence = 0;
        await pause(100);
      } else if (response.ok) {
        await displayFrame(response, revision);
      } else {
        await pause(400);
      }
    } catch {
      await pause(400);
    }
  }
}

async function updateSettings(running) {
  if (pending) return;
  pending = true;
  generation += 1;
  fps.disabled = toggle.disabled = true;
  let state;
  let issue;
  try {
    const response = await fetch("/api/settings", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ fps: Number(fps.value), running }),
      signal: AbortSignal.timeout(2500),
    });
    const result = await response.json();
    if (!response.ok) throw new Error(result.error);
    state = result;
  } catch (error) {
    issue = error;
  } finally {
    pending = false;
    showState(state || { phase });
    if (issue) showNotice(`设置未能应用。 ${issue.message}`);
  }
}

function showRobot(state) {
  const live = state.phase === "live";
  const badgePhase = { live: "live", starting: "starting", offline: "error" }[state.phase];
  if (robotBadge.dataset.phase !== badgePhase) {
    robotBadge.dataset.phase = badgePhase;
    robotBadge.textContent = { live: "在线", starting: "正在连接", offline: "离线" }[state.phase];
  }
  if (state.host) robotAddress.textContent = [state.model || state.robot, state.host].filter(Boolean).join(" · ");
  robotNotice.hidden = state.phase !== "offline";
  const getLabel = value => live ? robotLabels[value] || value || "—" : "—";
  robotMode.textContent = live && state.mode === "Running"
    ? (state.steady ? "已停稳" : "运动中")
    : getLabel(state.mode);
  robotSafety.textContent = getLabel(state.safety);
  robotSafety.dataset.warning = String(live && state.safety !== "Normal");
  robotOperation.textContent = getLabel(state.operation);
  robotRuntime.textContent = getLabel(state.runtime);
  for (const [fields, values] of [[robotJoints, state.joints_deg], [robotTcp, state.tcp_mm]]) {
    fields.forEach((field, index) => {
      field.textContent = live && Number.isFinite(values?.[index]) ? values[index].toFixed(1) : "—";
    });
  }
  do00.dataset.active = live && typeof state.do00 === "boolean" ? String(state.do00) : "unknown";
  do00.textContent = { true: "ON", false: "OFF", unknown: "—" }[do00.dataset.active];
}

async function pollRobot() {
  for (;;) {
    if (!document.hidden) {
      try {
        const response = await fetch("/api/robot", { signal: AbortSignal.timeout(1700) });
        if (!response.ok) throw new Error("Robot status request failed");
        showRobot(await response.json());
      } catch {
        showRobot({ phase: "offline" });
      }
    }
    await pause(450);
  }
}

fps.addEventListener("change", () => updateSettings(phase === "live"));
toggle.addEventListener("click", () => updateSettings(phase !== "live"));
pollStatus();
pollFrames();
pollRobot();
