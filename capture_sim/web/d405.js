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
const suctionOutputs = ["do00", "do01"].map(id => document.getElementById(id));
const pickStart = document.querySelector("#pick-start");
const pickMode = document.querySelector("#pick-mode");
const rollingMode = mode => mode === "mpc_rolling";
const dynamicMode = mode => mode === "mpc_dynamic" || rollingMode(mode);
const zoneMode = mode => mode === "mpc_zone" || dynamicMode(mode);
const mpcMode = mode => ["mpc", "mpc_fast", "mpc_adaptive"].includes(mode) || zoneMode(mode);
const followMode = mode => mode === "intercept" || mpcMode(mode);
const requestedMode = new URLSearchParams(location.search).get("mode");
if (followMode(requestedMode)) pickMode.value = requestedMode;
const pickPlan = document.querySelector("#pick-plan");
const pickPreposition = document.querySelector("#pick-preposition");
const pickStop = document.querySelector("#pick-stop");
const pickStatus = document.querySelector("#pick-status");
const pickNote = document.querySelector("#pick-note");
const pickError = document.querySelector("#pick-error");
const grabActions = document.querySelector("#grab-actions");
const hardwareDashboard = document.querySelector(".dashboard");
const hoverComparison = document.querySelector("#hover-comparison");
const demoPane = document.querySelector("#demo-pane");
const demoExample = document.querySelector("#demo-example");
const demoCheck = document.querySelector("#demo-check");
const demoStart = document.querySelector("#demo-start");
const demoStop = document.querySelector("#demo-stop");
const demoError = document.querySelector("#demo-error");
const demoLog = document.querySelector("#demo-log");
const hoverPlan = document.querySelector("#hover-plan");
const hoverTest = document.querySelector("#hover-test");
const hoverResults = document.querySelector("#hover-results");
const pickMetrics = document.querySelector("#pick-metrics");
const pickFields = {
  gap_mm: "#pick-gap", lateral_mm: "#pick-lateral", depth_mm: "#pick-depth", age_ms: "#pick-age",
  commands_sent: "#pick-commands", actual_shift_mm: "#pick-motion", target_speed_mm_s: "#pick-target-speed",
  target_turn_deg_s: "#pick-target-turn", speed_limit_mm_s: "#pick-speed-limit", turn_limit_deg_s: "#pick-turn-limit",
  ik_solves: "#pick-solves", servo_sends: "#pick-sends",
  horizon_ms: "#pick-horizon",
  mpc_ms: "#mpc-time", mpc_iterations: "#mpc-iterations",
  target_offset_mm: "#mpc-offset", target_angle_deg: "#mpc-angle",
  linear_weight: "#dual-linear", turn_weight: "#dual-turn", tick_ms: "#dual-tick", tick_max_ms: "#dual-max",
  ack_ms: "#dual-ack", ack_max_ms: "#dual-ack-max", connect_ms: "#dual-connect",
  sample_age_ms: "#dual-age", refresh_ms: "#dual-refresh",
};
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
let pick = { phase: "offline", active: false };
let pickPending = false;
let pickRevision = 0;
let pickRequestError = "";
let demo = { phase: "idle", active: false };
let demoPending = false;
let demoRevision = 0;
let demoRequestError = "";
let robotState = { phase: "starting" };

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
  updateControls();

  if (phase === "error") {
    showNotice(`正在尝试重连 D405。请检查 USB 连接及相机占用。${state.error ? ` ${state.error}` : ""}`);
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
    if (zoneMode(pickMode.value) && response.headers.has("X-Zone-Outline")) {
      const points = JSON.parse(response.headers.get("X-Zone-Outline"));
      const ctx = contexts[0];
      ctx.save();
      ctx.beginPath();
      points.forEach(([x,y], i) => i ? ctx.lineTo(x,y) : ctx.moveTo(x,y));
      ctx.closePath();
      ctx.fillStyle = "rgba(10,245,210,.14)";
      ctx.strokeStyle = "#50ffe3";
      ctx.lineWidth = 2;
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    }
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
      const zone = zoneMode(pickMode.value) ? "&zone=1" : "";
      const response = await fetch(`/api/frame?after=${sequence}${zone}`, { signal: AbortSignal.timeout(2500) });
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
  robotState = state;
  showPick();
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
  for (const output of suctionOutputs) {
    const on = state[output.id];
    output.dataset.active = live && typeof on === "boolean" ? String(on) : "unknown";
    output.textContent = { true: "ON", false: "OFF", unknown: "—" }[output.dataset.active];
  }
}

function updateZone(active) {
  document.getElementById("zone-pane").hidden = !active;
  document.querySelector("#mpc-offset-row dt").textContent = active ? "相对滚动参考点位移" : "相对起点位移 / 上限";
  document.querySelector("#mpc-angle-row dt").textContent = active ? "相对滚动参考点转角" : "相对起点转角 / 上限";
  if (!active) return;
  const data = pick.control_mode === pickMode.value ? pick : {};
  const point = document.getElementById("zone-point");
  const visible = Number.isFinite(data.zone_x_mm) && Number.isFinite(data.zone_z_mm);
  point.setAttribute("visibility", visible ? "visible" : "hidden");
  if (visible) {
    point.setAttribute("cx", data.zone_x_mm);
    point.setAttribute("cy", -data.zone_z_mm);
  }
  const value = (n, unit) => Number.isFinite(n) ? n + unit : "—";
  document.getElementById("zone-distance").textContent = data.zone_error_mm === 0 ? "区域内" : value(data.zone_error_mm, " mm");
  document.getElementById("zone-angle").textContent = value(data.zone_yaw_deg, "°");
  document.getElementById("zone-count").textContent = value(data.zone_rolls, " 次");
  document.getElementById("zone-global").textContent = value(data.zone_total_mm, " mm") + " / " + value(data.zone_total_deg, "°");
}

function updateDynamic(active) {
  document.getElementById("dynamic-pane").hidden = !active;
  if (!active) return;
  const info = pick.control_mode === pickMode.value ? pick : {};
  document.getElementById("flange-margin").hidden = !rollingMode(pickMode.value);
  document.getElementById("flange-room").textContent =
    Number.isFinite(info.flange_room_mm) && Number.isFinite(info.flange_room_deg)
      ? `${info.flange_room_mm} mm / ${info.flange_room_deg}°` : "—";
  const speed = (value, cap, unit) => Number.isFinite(value) && Number.isFinite(cap)
    ? `${value.toFixed(2)} / ${cap.toFixed(2)} ${unit}` : "—";
  document.getElementById("dynamic-linear").textContent = speed(info.planned_linear, info.dynamic_linear, "mm/s");
  document.getElementById("dynamic-angular").textContent = speed(info.planned_angular, info.dynamic_angular, "°/s");
  document.getElementById("dynamic-reason").textContent = (info.dynamic_burst ? "短时追赶 · " : "") + (info.dynamic_reason || "待预检");
  document.getElementById("dynamic-delay").textContent = Number.isFinite(info.dynamic_latency_ms) ? info.dynamic_latency_ms + " ms" : "—";
}

function updateControls() {
  const grabbing = pick.active || pickPending;
  const demoMode = pickMode.value === "demo";
  const intercept = followMode(pickMode.value);
  const mpc = mpcMode(pickMode.value);
  const zone = zoneMode(pickMode.value);
  const dynamic = dynamicMode(pickMode.value);
  const rolling = rollingMode(pickMode.value);
  updateDynamic(dynamic);
  const fast = pickMode.value === "mpc_fast" || zone;
  const dual = pickMode.value === "mpc_adaptive" || zone;
  updateZone(zone);
  const movingMode = pickMode.value === "moving" || intercept;
  document.getElementById("intercept-info").hidden = !intercept || (pick.active && !followMode(pick.control_mode));
  const limits = document.getElementById("mpc-limits");
  limits.hidden = document.getElementById("mpc-info").hidden = !mpc || (pick.active && !mpcMode(pick.control_mode));
  const rates = fast ? "提速档 · 24 mm/s、7.16°/s" : dual ? "双频档 · 21 mm/s、6.02°/s" : "标准档 · 21 mm/s、6.02°/s";
  const info = dual ? "自适应预测 · 60 ms 规划，30 ms 目标发送间隔。每段 2 个平滑关节点，数据过期或规划超时即中止。"
    : "MPC 实验 · 每 60 ms 优化未来 10 步，仅执行第一步。先检查模型和悬停路线，再启动实机。";
  document.getElementById("mpc-info").textContent = info;
  limits.textContent = rates + "（末端规划上限） · 本轮目标相对起点最多偏移 45 mm、转动 14°。切换档位后请重新预检。";
  if (zone) limits.textContent = "末端上限 24 mm/s、7.16°/s · 局部 45 mm / 14° · 全局 90 mm / 25° · 启动前请核对板型与运动范围。";
  if (dynamic) limits.textContent = "动态规划峰值 24.6 mm/s、7.79°/s · 局部 45 mm / 14° · 全局 90 mm / 25° · 切换档位请重新预检。";
  if (rolling) limits.textContent = "标定板按滚动参考检查 45 mm / 14°，相对起点的偏移仅供观察。法兰仍限起点 240 mm / 25°。动态规划峰值 24.6 mm/s、7.79°/s。";
  const demonstrating = demo.active || demoPending;
  document.getElementById("mpc-replay").hidden = !mpc || fast || dual || grabbing || demonstrating;
  document.getElementById("dual-compare").hidden = !mpc || fast || grabbing || demonstrating;
  grabActions.hidden = demoMode;
  demoPane.hidden = !demoMode;
  hoverComparison.hidden = demoMode || movingMode;
  hardwareDashboard.hidden = demoMode;
  pickMode.disabled = grabbing || demonstrating;
  demoExample.disabled = demonstrating;
  demoCheck.disabled = grabbing || demonstrating || demo.phase === "offline";
  demoStart.disabled = demoCheck.disabled || demo.phase !== "ready" || demo.example !== demoExample.value;
  demoStop.disabled = !demo.active || demoPending;
  toggle.disabled = pending || grabbing || !["live", "paused", "error"].includes(phase);
  fps.disabled = pending || grabbing || !supported || !["live", "paused"].includes(phase);
  pickPlan.disabled = demoMode || demonstrating || pending || grabbing || pick.phase === "offline" || phase !== "live"
    || robotState.phase !== "live" || robotState.mode !== "Running" || robotState.safety !== "Normal"
    || robotState.runtime !== "Stopped" || robotState.steady !== true;
  pickStart.disabled = pickPlan.disabled || robotState.operation !== "Manual"
    || suctionOutputs.some(output => robotState[output.id] !== false);
  if (intercept) pickPlan.disabled = pickStart.disabled;
  if (mpc && (pick.phase !== "mpc_ready" || pick.control_mode !== pickMode.value)) pickStart.disabled = true;
  pickPlan.textContent = mpc ? "检查 MPC 路线" : intercept ? "检查跟随路线" : movingMode ? "检查移动板路线" : "检查预对位";
  pickStart.textContent = zone ? "启动区域跟随（不开阀）" : dual ? "启动双频跟随（不开阀）" : fast ? "启动提速 MPC（不开阀）" : mpc ? "启动实机 MPC（不开阀）" : intercept ? "开始跟随（不开阀）" : "开始抓取";
  if (dynamic) pickStart.textContent = "启动动态跟随（不开阀）";
  if (rolling) pickStart.textContent = "启动滚动跟随（不开阀）";
  pickPreposition.hidden = movingMode;
  pickPreposition.textContent = pick.coarse_stage && pick.planned_mode === pickMode.value ? "移到中继点" : "移动到预对位";
  pickPreposition.disabled = movingMode || pickStart.disabled || pick.phase !== "planned" || pick.planned_mode !== pickMode.value;
  hoverPlan.disabled = pickPlan.disabled;
  hoverTest.disabled = pickStart.disabled || !pick.hover_ready
    || (pickMode.value === "github" && Boolean(pick.hover_github_error));
  pickStop.disabled = pickPending || !pick.active || pick.phase === "stopping";
}

function showDemo() {
  const selected = demo.example === demoExample.value;
  const labels = {
    offline: "演示服务未连接", idle: "选择示例后检查本机 AuboSim",
    ready: "AuboSim 已通过检查", running: "原版演示正在运行",
    stopped: "仿真演示已停稳", fault: "演示检查或运行失败",
    finished: `演示进程已退出 · 返回码 ${demo.exit_code}`,
  };
  const label = demoPending ? "正在处理演示请求" : labels[selected ? demo.phase : "idle"];
  if (pickStatus.textContent !== label) pickStatus.textContent = label;
  const error = demoRequestError || (selected ? demo.error : "") || "";
  if (demoError.textContent !== error) demoError.textContent = error;
  demoError.hidden = !error;
  const log = (selected ? demo.log : "") || "";
  if (demoLog.textContent !== log) demoLog.textContent = log;
  demoLog.hidden = !log;
}

function showPick() {
  if (pick.active && followMode(pick.control_mode)) pickMode.value = pick.control_mode;
  if (pick.active && pickMode.value === "demo") pickMode.value = "intercept";
  updateControls();
  if (pickMode.value === "demo") {
    pickMetrics.hidden = pickNote.hidden = pickError.hidden = true;
    showDemo();
    return;
  }
  const labels = {
    offline: "抓取服务未连接", waiting: "正在预检并定位标签", tracking: "连续视觉对位与靠近",
    intercept_ready: "仅跟随 · 初始悬停路线已通过检查",
    intercept_align: "向悬停点对位 · 实时修正",
    intercept_aim: "预测拦截 · 向预计悬停点移动",
    intercept_track: "实时跟随 · 匹配板速并保持间隙",
    intercept_done: "本轮跟随计时结束 · 已停稳",
    mpc_model: "正在校验 MPC 模型与控制柜正解",
    mpc_ready: "MPC 初始悬停路线与首步试算通过",
    mpc_opening: "MPC 正在启动伺服 · 尚未发送运动指令",
    mpc_runtime: "双频 MPC 正在初始化通信并确认控制柜运行时 · 尚未下发运动指令",
    mpc_enabling: "双频 MPC 正在确认伺服模式 · 尚未下发运动指令",
    mpc_first_send: "双频 MPC 正在校验并发送首个关节点",
    mpc_reacquire: "MPC 正在重新采样并复核悬停路线 · 请保持标签可见",
    mpc_first_step: "MPC 正在计算并校验首条运动指令",
    mpc_follow: "MPC 滚动预测 · 仅悬停跟随",
    mpc_dual_follow: pick.control_mode === "mpc_rolling" ? "连续滚动区域 MPC · 跟随中"
      : pick.control_mode === "mpc_dynamic" ? "动态速度区域 MPC · 跟随中"
      : pick.control_mode === "mpc_zone" ? "区域 MPC · 双频跟随中" : "自适应 MPC · 双频跟随中",
    mpc_done: "MPC 跟随结束 · 已停稳",
    moving_ready: "移动板路线初检通过", moving_recheck: "目标移出吸取窗口 · 正在重新定位",
    moving_planning: "正在检查移动板预对位路线",
    moving_prepositioning: "移动板低速预对位 · 持续监测板速与间隙",
    moving_reacquire: "预对位已停稳 · 正在重新测量板速并检查精跟随路线",
    moving_route_recheck: "横移接近本段边界 · 已停稳，正在复检下一段路线",
    planning: "正在检查候选视点和后续抓取路线",
    planned: pick.coarse_stage ? "找到中继观察位 · 等待执行" : "找到预对位点 · 等待执行",
    prepositioning: "低速移动到预对位点", prepositioned: "精抓起点已通过检查",
    coarse_prepositioning: "MoveLine 移到中继观察位", coarse_rechecking: "已到中继观察位 · 正在复拍",
    hover_ready: "悬停对照路线已检查", hover_done: "悬停对照测试结束",
    github_handoff_check: "正在检查 GitHub 接管路线",
    github_servo_start: "正在启动 ServoJ · 等待首条指令回执",
    fixed_prepositioning: "MoveLine 低速预对位", fixed_tracking: "MoveLine 靠近抓取点",
    settling: "正在停稳并复核位姿", valve: "正在开启并确认 DO00、DO01", stopping: "正在停止伺服",
    return_check: "两路已开启 · 正在检查回位路线", returning: "带载返回本轮起点",
    stopped: "本轮已停止", fault: "本轮已中断",
    engaged: pick.returned_to_start ? "已返回本轮起点 · 两路保持开启" : "本轮已确认两路开启 · 真空反馈未接入",
  };
  const enabled = suctionOutputs.filter(output => robotState[output.id] === true)
    .map(output => output.id.toUpperCase());
  const idle = robotState.phase !== "live" || phase !== "live" ? "等待相机和控制柜上线"
    : enabled.length ? `${enabled.join("、")} 已开启，请先在示教器上确认并复位`
      : mpcMode(pickMode.value) && !pickPlan.disabled ? "请按当前速度档检查 MPC 路线，确认运动范围净空后再启动"
      : pickStart.disabled ? "等待控制柜就绪并停稳" : followMode(pickMode.value)
        ? "请先检查跟随路线，确认现场净空后再启动" : "确认运动范围净空后，可开始单次抓取";
  const githubLabels = {
    APPROACH: "GitHub 粗接近", MATCH_SPEED: "GitHub 精跟随 · 匹配速度",
    VELOCITY_SYNCHRONIZED: "GitHub 速度已同步 · 核对位姿", SYNC_READY: "GitHub 同步就绪 · 等待停稳",
  };
  const trackingBoard = Number.isFinite(pick.target_speed_mm_s);
  const differentMode = !pick.active && pick.phase !== "fault"
    && ((followMode(pickMode.value) || followMode(pick.control_mode)) && pickMode.value !== pick.control_mode)
    && !["idle", "offline", "stopped"].includes(pick.phase);
  const otherActive = pick.active && followMode(pickMode.value) && !followMode(pick.control_mode);
  const label = otherActive ? "其他控制模式正在运行 · 请核对实机状态" : differentMode ? idle : pick.phase === "github_follow"
    ? (pick.actual_motion ? `实机已动 · ${githubLabels[pick.github_phase]}` : "指令已受理 · 等待实机位移")
    : pick.phase === "tracking" && pick.follow_only ? "快速跟随 · 保持间隙，等待减速"
    : pick.phase === "tracking" && trackingBoard && !pick.capture_window
      ? "正在跟随移动板 · 等待低速吸取窗口" : labels[pick.phase] || idle;
  if (pickStatus.textContent !== label) pickStatus.textContent = label;
  const fixedMove = ["coarse_prepositioning", "fixed_prepositioning", "fixed_tracking", "returning"].includes(pick.phase);
  const useWaypointDistance = fixedMove || ["prepositioning", "moving_prepositioning"].includes(pick.phase);
  const showServoFeedback = Number.isInteger(pick.commands_sent);
  const servoFeedbackOnly = showServoFeedback && pick.phase === "fault";
  const following = Number.isFinite(pick.horizon_ms);
  pickMetrics.hidden = !useWaypointDistance && !showServoFeedback && pick.phase !== "tracking" && !following;
  document.querySelector("#pick-gap-row dt").textContent = following ? "法向间隙" : "剩余距离";
  document.getElementById("pick-horizon-row").hidden = !following;
  document.querySelector("#pick-horizon-row dt").textContent = Number.isFinite(pick.mpc_ms) ? "预测时域" : "预测提前量";
  document.getElementById("mpc-row").hidden = !Number.isFinite(pick.mpc_ms);
  document.getElementById("mpc-offset-row").hidden = !Number.isFinite(pick.target_offset_mm);
  document.getElementById("mpc-angle-row").hidden = !Number.isFinite(pick.target_angle_deg);
  document.getElementById("dual-weight-row").hidden = !Number.isFinite(pick.linear_weight);
  document.getElementById("dual-tick-row").hidden = !Number.isFinite(pick.linear_weight);
  document.getElementById("dual-ack-row").hidden = !Number.isFinite(pick.ack_ms);
  document.getElementById("dual-connect-row").hidden = !Number.isFinite(pick.connect_ms);
  document.getElementById("pick-gap-row").hidden = servoFeedbackOnly;
  document.getElementById("pick-lateral-row").hidden = useWaypointDistance || servoFeedbackOnly;
  document.getElementById("pick-depth-row").hidden = fixedMove || servoFeedbackOnly;
  document.getElementById("pick-age-row").hidden = fixedMove || servoFeedbackOnly;
  const dualAge = Number.isFinite(pick.sample_age_ms);
  document.getElementById("dual-age-row").hidden = !dualAge;
  document.querySelector("#pick-age-row dt").textContent = dualAge ? "发送时图像帧龄 / 上限 160 ms" : "图像延迟";
  document.getElementById("pick-commands-row").hidden = !showServoFeedback;
  document.getElementById("pick-motion-row").hidden = !showServoFeedback;
  document.getElementById("pick-target-speed-row").hidden = !trackingBoard;
  document.getElementById("pick-target-turn-row").hidden = !trackingBoard;
  document.getElementById("pick-cycles-row").hidden = !Number.isInteger(pick.ik_solves);
  for (const [metric, selector] of Object.entries(pickFields)) {
    const value = metric === "gap_mm" && useWaypointDistance ? pick.remaining_mm : pick[metric];
    document.querySelector(selector).textContent = value ?? "—";
  }
  const modeChanged = pick.phase === "planned" && pick.planned_mode !== pickMode.value;
  const note = differentMode ? "" : modeChanged ? "已切换控制模式，请重新检查预对位。" : (pick.note || "")
    + (pick.phase === "planned" && enabled.length ? `${enabled.join("、")} 已开启，请托稳工件并复位输出后再移动。` : "");
  if (pickNote.textContent !== note) pickNote.textContent = note;
  pickNote.hidden = !note;
  const failedMode = [...pickMode.options].find(option => option.value === pick.control_mode)?.textContent;
  const failedStage = pick.failed_stage === "github_follow" ? "ServoJ 悬停" : labels[pick.failed_stage];
  const failure = pick.error ? [failedMode, failedStage, pick.error].filter(Boolean).join(" · ") : "";
  const error = pickRequestError || failure || pick.hover_github_error || "";
  if (pickError.textContent !== error) pickError.textContent = error;
  pickError.hidden = !error;
  const results = Object.entries(pick.hover_results || {}).map(([mode, result]) => {
    const label = mode === "fixed" ? "MoveLine" : "GitHub ServoJ";
    const speed = result.speed_std_mm_s === null ? "—" : `${result.speed_std_mm_s} mm/s`;
    const frames = result.frames ? `${result.valid_frames}/${result.frames}` : "—";
    const interval = result.send_p95_ms === null ? "" : ` · 发送间隔 P95 ${result.send_p95_ms} ms`;
    return `${label} · ${result.seconds} s · 中段速度标准差 ${speed} · 标签有深度帧 ${frames}${interval}`;
  }).join("\n");
  if (hoverResults.textContent !== results) hoverResults.textContent = results;
  hoverResults.hidden = !results;
}

async function pollDemo() {
  for (;;) {
    if (pickMode.value === "demo" || demo.active) {
      const revision = demoRevision;
      try {
        const response = await fetch("/api/demo", { signal: AbortSignal.timeout(3500) });
        if (!response.ok) throw new Error("演示服务未响应");
        const state = await response.json();
        if (revision === demoRevision && !demoPending) demo = state;
      } catch {
        if (revision === demoRevision && !demoPending) demo = { ...demo, phase: "offline" };
      }
      showPick();
    }
    await pause(350);
  }
}

async function commandDemo(action) {
  if (demoPending) return;
  demoRevision++;
  demoPending = true;
  demoRequestError = "";
  showPick();
  try {
    const response = await fetch("/api/demo", {
      method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ action, example: demoExample.value }), signal: AbortSignal.timeout(7000),
    });
    const state = await response.json();
    if (!response.ok) throw new Error(state.error);
    demo = state;
  } catch (error) {
    demoRequestError = error.name === "TimeoutError" ? "请求结果待确认，请查看演示状态。" : error.message;
  } finally {
    demoRevision++;
    demoPending = false;
    showPick();
  }
}

async function pollPick() {
  for (;;) {
    const revision = pickRevision;
    try {
      const response = await fetch("/api/pick", { signal: AbortSignal.timeout(1500) });
      if (!response.ok) throw new Error("抓取服务未响应");
      const state = await response.json();
      if (revision === pickRevision && !pickPending) pick = state;
    } catch {
      if (revision === pickRevision && !pickPending) pick = { ...pick, phase: "offline" };
    }
    showPick();
    await pause(230);
  }
}

async function commandPick(action) {
  if (pickPending) return;
  pickRevision++;
  pickPending = true;
  pickRequestError = "";
  showPick();
  try {
    const response = await fetch("/api/pick", {
      method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ action, mode: pickMode.value }), signal: AbortSignal.timeout(1800),
    });
    const state = await response.json();
    if (!response.ok) throw new Error(state.error);
    pick = state;
  } catch (error) {
    pickRequestError = error.name === "TimeoutError" ? "请求结果待确认，请查看抓取状态或示教器。" : error.message;
  } finally {
    pickRevision++;
    pickPending = false;
    showPick();
  }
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

function setupMpcReplay() {
  const pane = document.querySelector("#mpc-replay");
  const slider = document.querySelector("#replay-frame");
  const play = document.querySelector("#replay-play");
  const summary = document.querySelector("#replay-summary");
  const canvas = document.querySelector("#replay-chart");
  const ctx = canvas.getContext("2d");
  let frames, timer;
  function pauseReplay() {
    clearInterval(timer);
    timer = null;
    play.textContent = "播放模拟";
  }
  function draw() {
    if (!frames) return;
    const index = Number(slider.value);
    const [time, , , gap, error] = frames[index];
    document.querySelector("#replay-readout").textContent =
      `${time.toFixed(2)} s · 法向间隙 ${gap.toFixed(1)} mm · 三维偏差 ${error.toFixed(2)} mm`;
    const w = canvas.clientWidth, h = canvas.clientHeight;
    const scale = window.devicePixelRatio || 1;
    canvas.width = w * scale;
    canvas.height = h * scale;
    ctx.scale(scale, scale);
    const x = i => 40 + i * (w - 55) / (frames.length - 1);
    const y = mm => 30 + (20 - mm) * (h - 58) / 30;
    ctx.font = "12px system-ui";
    for (const value of [-10, 0, 10, 20]) {
      ctx.fillStyle = "#adbccc";
      ctx.fillText(value, 4, y(value) + 4);
      ctx.fillStyle = "#293643";
      ctx.fillRect(33, y(value), w - 42, 1);
    }
    for (const [col, color, label] of [[1, "#ffc27e", "目标 X (mm)"], [2, "#84efdb", "模拟末端 X (mm)"]]) {
      ctx.fillStyle = ctx.strokeStyle = color;
      ctx.fillText(label, 38 + (col - 1) * 110, 14);
      ctx.beginPath();
      ctx.lineWidth = 2;
      ctx.setLineDash(col === 1 ? [5, 4] : []);
      frames.forEach((row, i) => ctx.lineTo(x(i), y(row[col])));
      ctx.stroke();
      ctx.beginPath();
      ctx.arc(x(index), y(frames[index][col]), 4, 0, Math.PI * 2);
      ctx.fill();
    }
    ctx.fillStyle = "#adbccc";
    ctx.fillRect(x(index), 23, 1, h - 43);
    for (let i = 0; i < frames.length; i += 100) ctx.fillText(frames[i][0] + "s", x(i), h - 4);
  }
  slider.addEventListener("input", () => { pauseReplay(); draw(); });
  play.addEventListener("click", () => {
    if (timer) return pauseReplay();
    if (slider.value === slider.max) slider.value = 0;
    play.textContent = "暂停回放";
    timer = setInterval(() => {
      if (pane.hidden || !pane.open || slider.value === slider.max) return pauseReplay();
      slider.value = Number(slider.value) + 1;
      draw();
    }, 60);
  });
  window.addEventListener("resize", () => { if (pane.open && !pane.hidden) draw(); });
  pane.addEventListener("toggle", async () => {
    if (!pane.open) return pauseReplay();
    if (frames) return draw();
    try {
      const response = await fetch("/api/mpc-replay");
      const result = await response.json();
      if (!response.ok) throw new Error(result.error);
      frames = result.samples;
      slider.max = frames.length - 1;
      slider.value = Math.floor(frames.length * .6);
      summary.textContent = `理想伺服模拟 · 11 秒开始横移 · 跟随均方根误差 ${result.rms_mm} mm · 求解 P95 ${result.p95_ms} ms · 峰值加速度 ${result.peak_accel} rad/s²`;
      document.querySelector("#replay-data").hidden = false;
      draw();
    } catch (error) { summary.textContent = error.message; }
  });
  pane.open = requestedMode === "mpc";
}
function setupDualComparison() {
  const pane = document.getElementById("dual-compare");
  const canvas = document.getElementById("dual-chart");
  const summary = document.getElementById("dual-summary");
  let data;
  function plot() {
    if (!data || !pane.open || pane.hidden) return;
    const w = canvas.clientWidth, h = canvas.clientHeight;
    const scale = window.devicePixelRatio || 1;
    canvas.width = w * scale;
    canvas.height = h * scale;
    const ctx = canvas.getContext("2d");
    ctx.scale(scale, scale);
    ctx.font = "12px system-ui";
    const x = t => 36 + t / 18.1 * (w - 56);
    const y = n => 24 + (15 - n) / 30 * (h - 44);
    ctx.fillStyle = "#adbccc";
    for (const t of [0, 6, 12, 18]) ctx.fillText(t + "s", x(t)-6, h-3);
    for (const n of [-10, 0, 10]) {
      ctx.fillText(n, 3, y(n)+4);
      ctx.fillRect(30, y(n), w-42, .4);
    }
    const labels = ["目标 X (mm)", "标准档", "双频档"];
    ["#ffc27e", "#a0adff", "#84efdb"].forEach((color, index) => {
      ctx.fillStyle = ctx.strokeStyle = color;
      ctx.fillText(labels[index], 8 + index * Math.min(w / 3, 120), 14);
      ctx.lineWidth = 1.8;
      ctx.setLineDash(index ? [] : [4, 3]);
      ctx.beginPath();
      for (const row of data.samples) ctx.lineTo(x(row[0]), y(row[index+1]));
      ctx.stroke();
    });
  }
  new ResizeObserver(plot).observe(canvas);
  pane.addEventListener("toggle", async () => {
    if (!pane.open || data) return plot();
    try {
      const response = await fetch("/api/mpc-compare");
      const result = await response.json();
      if (!response.ok) throw new Error(result.error);
      data = result;
      for (const [i, name] of ["base", "dual"].entries()) {
        document.getElementById(name+"-speed").textContent = data.metrics[i].speed.toFixed(2)+" mm/s";
        document.getElementById(name+"-error").textContent = data.metrics[i].error.toFixed(2)+" mm";
      }
      summary.textContent = "含模拟视觉噪声 · 前 6 秒静止，随后横向往返 · 数值越低越好，仅供离线对比。";
      document.getElementById("dual-results").hidden = false;
      plot();
    } catch (error) { summary.textContent = error.message; }
  });
  pane.open = requestedMode === "mpc_adaptive";
}
setupMpcReplay();
setupDualComparison();
fps.addEventListener("change", () => updateSettings(phase === "live"));
toggle.addEventListener("click", () => updateSettings(phase !== "live"));
pickStart.addEventListener("click", () => commandPick("start"));
pickPlan.addEventListener("click", () => commandPick("plan"));
pickPreposition.addEventListener("click", () => commandPick("preposition"));
pickMode.addEventListener("change", showPick);
demoExample.addEventListener("change", () => { demoRequestError = ""; showPick(); });
demoCheck.addEventListener("click", () => commandDemo("check"));
demoStart.addEventListener("click", () => commandDemo("start"));
demoStop.addEventListener("click", () => commandDemo("stop"));
hoverPlan.addEventListener("click", () => commandPick("hover_plan"));
hoverTest.addEventListener("click", () => commandPick("hover_test"));
pickStop.addEventListener("click", () => commandPick("stop"));
pollStatus();
pollFrames();
pollRobot();
pollPick();
pollDemo();
