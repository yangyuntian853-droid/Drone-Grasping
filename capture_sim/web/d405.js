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
if (new URLSearchParams(location.search).get("mode") === "intercept") pickMode.value = "intercept";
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

function updateControls() {
  const grabbing = pick.active || pickPending;
  const demoMode = pickMode.value === "demo";
  const intercept = pickMode.value === "intercept";
  const movingMode = pickMode.value === "moving" || intercept;
  document.getElementById("intercept-info").hidden = !intercept || (pick.active && pick.control_mode !== "intercept");
  const demonstrating = demo.active || demoPending;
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
  pickPlan.textContent = intercept ? "检查跟随路线" : movingMode ? "检查移动板路线" : "检查预对位";
  pickStart.textContent = intercept ? "开始跟随（不开阀）" : "开始抓取";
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
  if (pick.active && pick.control_mode === "intercept") pickMode.value = "intercept";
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
      : pickStart.disabled ? "等待控制柜就绪并停稳" : pickMode.value === "intercept"
        ? "请先检查跟随路线，确认现场净空后再启动" : "确认运动范围净空后，可开始单次抓取";
  const githubLabels = {
    APPROACH: "GitHub 粗接近", MATCH_SPEED: "GitHub 精跟随 · 匹配速度",
    VELOCITY_SYNCHRONIZED: "GitHub 速度已同步 · 核对位姿", SYNC_READY: "GitHub 同步就绪 · 等待停稳",
  };
  const trackingBoard = Number.isFinite(pick.target_speed_mm_s);
  const differentMode = !pick.active && pick.phase !== "fault"
    && ((pickMode.value === "intercept") !== pick.phase.startsWith("intercept_"))
    && !["idle", "offline", "stopped"].includes(pick.phase);
  const otherActive = pick.active && pickMode.value === "intercept" && pick.control_mode !== "intercept";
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
  document.getElementById("pick-gap-row").hidden = servoFeedbackOnly;
  document.getElementById("pick-lateral-row").hidden = useWaypointDistance || servoFeedbackOnly;
  document.getElementById("pick-depth-row").hidden = fixedMove || servoFeedbackOnly;
  document.getElementById("pick-age-row").hidden = fixedMove || servoFeedbackOnly;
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
