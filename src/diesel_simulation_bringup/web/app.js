"use strict";

const canvas = document.querySelector("#map");
const context = canvas.getContext("2d");
const raster = document.createElement("canvas");
const rasterContext = raster.getContext("2d");
const occupancy = document.createElement("canvas");
const occupancyContext = occupancy.getContext("2d");
const sceneOptions = document.querySelector("#scene-options");
const sceneStatus = document.querySelector("#scene-status");
const topView = document.querySelector("#top-view");
const sliceView = document.querySelector("#slice-view");
const sliceHeight = document.querySelector("#slice-height");
const sliceValue = document.querySelector("#slice-value");
const showOccupancy = document.querySelector("#show-occupancy");
const redTunnel = document.querySelector("#red-tunnel");
const blueTunnel = document.querySelector("#blue-tunnel");
const mapEmpty = document.querySelector("#map-empty");
const mapMeta = document.querySelector("#map-meta");
const poseLabel = document.querySelector("#pose");
const namespace = document.querySelector("#namespace");
const connection = document.querySelector("#connection");
const readiness = document.querySelector("#readiness");
const checks = document.querySelector("#checks");
const goalForm = document.querySelector("#goal-form");
const goalX = document.querySelector("#goal-x");
const goalY = document.querySelector("#goal-y");
const goalYaw = document.querySelector("#goal-yaw");
const previewButton = document.querySelector("#preview");
const executeButton = document.querySelector("#execute");
const cancelButton = document.querySelector("#cancel");
const fillA3Button = document.querySelector("#fill-a3");
const testButtons = document.querySelectorAll("#test-buttons button");
const taskStatus = document.querySelector("#task-status");
const testStatus = document.querySelector("#test-status");
const testOutput = document.querySelector("#test-output");
const commandError = document.querySelector("#command-error");
const checkLabels = {
    clock: "仿真时钟",
    map: "导航栅格",
    costmap: "全局代价地图",
    localization: "定位",
    pose_bounds: "位姿范围",
    truth: "物理真值",
    tf: "导航 TF",
    map_server: "地图服务",
    planner_server: "规划器",
    controller_server: "控制器",
    bt_navigator: "导航器",
    action: "导航 Action",
};

let grid = null;
let snapshot = null;
let sending = false;
let stateRequest = 0;
let serverSession = null;
let scene = null;
let sceneRequested = false;
let sceneError = "";
let slice = null;
let view = "top";
let sliceRequest = 0;
let sliceTimer = null;
let sliceStatus = "";
const DRAW_SCALE = 2;

function setStatus(element, text, level) {
    element.dataset.level = level;
    if (element.textContent !== text) {
        element.textContent = text;
    }
}

function buildRaster(map) {
    raster.width = map.width;
    raster.height = map.height;
    occupancy.width = map.width;
    occupancy.height = map.height;
    const image = rasterContext.createImageData(map.width, map.height);
    const mask = occupancyContext.createImageData(map.width, map.height);
    for (let y = 0; y < map.height; y += 1) {
        // OccupancyGrid 的原点在左下角，画布的原点在左上角。
        const canvasRow = map.height - 1 - y;
        for (let x = 0; x < map.width; x += 1) {
            const cell = map.cells[y * map.width + x];
            const pixel = 4 * (canvasRow * map.width + x);
            if (cell < 0) {
                image.data.set([98, 115, 128, 255], pixel);
                mask.data.set([142, 160, 172, 110], pixel);
            } else {
                const strength = Math.min(100, cell) / 100;
                image.data.set([60 + 58 * strength, 103 - 43 * strength, 99 - 30 * strength, 255], pixel);
                mask.data.set([237, 88, 160, Math.round(150 * strength)], pixel);
            }
        }
    }
    rasterContext.putImageData(image, 0, 0);
    occupancyContext.putImageData(mask, 0, 0);
    canvas.width = map.width * DRAW_SCALE;
    canvas.height = map.height * DRAW_SCALE;
    context.setTransform(DRAW_SCALE, 0, 0, DRAW_SCALE, 0, 0);
}

function mapPoint(map, pose) {
    const dx = pose.x - map.origin.x;
    const dy = pose.y - map.origin.y;
    const cos = Math.cos(map.origin.yaw);
    const sin = Math.sin(map.origin.yaw);
    return {
        x: (cos * dx + sin * dy) / map.resolution,
        y: map.height - (-sin * dx + cos * dy) / map.resolution,
        heading: map.origin.yaw - pose.yaw,
    };
}

function clickPoint(map, event) {
    const bounds = canvas.getBoundingClientRect();
    const scale = Math.min(bounds.width / map.width, bounds.height / map.height);
    const col = (event.clientX - bounds.left - (bounds.width - map.width * scale) / 2) / scale;
    const y = (event.clientY - bounds.top - (bounds.height - map.height * scale) / 2) / scale;
    if (col < 0 || col >= map.width || y < 0 || y >= map.height) {
        return null;
    }
    const dx = col * map.resolution;
    const dy = (map.height - y) * map.resolution;
    const cos = Math.cos(map.origin.yaw);
    const sin = Math.sin(map.origin.yaw);
    return { x: map.origin.x + cos * dx - sin * dy, y: map.origin.y + sin * dx + cos * dy };
}

function drawLine(points, color, width) {
    if (points.length < 2) return;
    context.beginPath();
    for (const [index, [x, y]] of points.entries()) {
        const p = mapPoint(grid, { x, y, yaw: 0 });
        if (index === 0) context.moveTo(p.x, p.y);
        else context.lineTo(p.x, p.y);
    }
    context.strokeStyle = color;
    context.lineWidth = width;
    context.stroke();
}

function sceneMatches(map) {
    if (!scene || !map) return false;
    const spec = scene.spec;
    const near = (a, b) => Math.abs(a - b) < 1e-6;
    return map.frame === spec.frame && map.width === spec.width && map.height === spec.height
        && near(map.resolution, spec.resolution) && near(map.origin.x, spec.origin.x)
        && near(map.origin.y, spec.origin.y) && near(map.origin.yaw, spec.origin.yaw);
}

function drawScene(state) {
    const available = sceneMatches(grid);
    sceneOptions.hidden = redTunnel.hidden = blueTunnel.hidden = !available;
    showOccupancy.disabled = !available;
    sceneStatus.textContent = sceneError || (scene && grid && !available
        ? "场地与当前导航地图坐标不一致" : available && view === "slice" ? sliceStatus : "");
    if (!grid) return;
    if (!available) {
        context.drawImage(raster, 0, 0);
        if (state.tunnel_rect) drawTunnel(state.tunnel_rect, "#ff7878");
        return;
    }

    context.fillStyle = "#252c31";
    context.fillRect(0, 0, grid.width, grid.height);
    if (view === "top") {
        const [width, height] = scene.spec.field_size;
        const corner = mapPoint(grid, { x: 0, y: height, yaw: 0 });
        context.imageSmoothingEnabled = true;
        context.drawImage(scene.texture, corner.x, corner.y, width / grid.resolution, height / grid.resolution);
        context.imageSmoothingEnabled = false;
        context.drawImage(scene.top, 0, 0);
    } else if (slice) {
        context.drawImage(slice, 0, 0);
    }
    if (showOccupancy.checked) context.drawImage(occupancy, 0, 0);
    drawTunnel(scene.spec.tunnels.red, "#ff7878");
    drawTunnel(scene.spec.tunnels.blue, "#66cbff");
}

function drawTunnel(rect, color) {
    const [x0, x1, y0, y1] = rect;
    drawLine([[x0, y0], [x1, y0], [x1, y1], [x0, y1], [x0, y0]], color, 1.2);
}

function drawMap(pose, cached = false, state = {}) {
    canvas.hidden = grid === null;
    mapEmpty.hidden = grid !== null;
    const position = pose === null
        ? null
        : `(${pose.x.toFixed(2)}, ${pose.y.toFixed(2)}) m · ${Math.round(pose.yaw * 180 / Math.PI)}°`;
    poseLabel.textContent = position ?? "机器人位姿暂不可用";
    drawScene(state);
    if (grid === null) {
        mapMeta.textContent = "—";
        return;
    }

    const heightLabel = sceneMatches(grid) && view === "slice" ? ` · Z=${sliceHeight.valueAsNumber.toFixed(3)} m` : "";
    mapMeta.textContent = `${grid.frame} · ${grid.resolution.toFixed(3)} m/格${heightLabel}${cached ? " · 缓存地图" : ""}`;
    drawLine(state.task?.map_revision === grid.revision ? state.task.path : [], "#2563eb", 2.5);
    drawLine(state.pose_trace ?? [], "#008b75", 2);
    drawLine(state.truth_trace ?? [], "#be6819", 2);
    for (const [marker, color] of [[state.truth_pose, "#be6819"],
        [state.task?.map_revision === grid.revision ? state.task.target : null, "#2563eb"]]) {
        if (!marker) continue;
        const point = mapPoint(grid, marker);
        context.beginPath();
        context.arc(point.x, point.y, 4, 0, 2 * Math.PI);
        context.fillStyle = color;
        context.fill();
    }
    if (pose === null) {
        return;
    }

    const { x, y, heading } = mapPoint(grid, pose);
    if (x < 0 || x >= grid.width || y <= 0 || y > grid.height) {
        poseLabel.textContent = `${position} · 地图范围外`;
        return;
    }

    // 箭头随栅格大小缩放，确保自适应画布中仍清晰可见。
    const size = Math.max(3, Math.min(grid.width, grid.height) / 40);
    context.save();
    context.translate(x, y);
    context.rotate(heading);
    context.beginPath();
    context.moveTo(size * 1.5, 0);
    context.lineTo(-size, -size);
    context.lineTo(-size * 0.55, 0);
    context.lineTo(-size, size);
    context.closePath();
    context.fillStyle = "#008b75";
    context.strokeStyle = "#f1fffb";
    context.lineWidth = size / 4;
    context.fill();
    context.stroke();
    context.restore();
}

function redraw() {
    drawMap(snapshot?.pose ?? null, snapshot?.checks.map_server.level !== "ready", snapshot ?? {});
}

function loadImage(path) {
    return new Promise((resolve, reject) => {
        const image = new Image();
        image.onload = () => resolve(image);
        image.onerror = reject;
        image.src = path;
    });
}

async function loadScene(session) {
    try {
        const response = await fetch("/api/scene", { signal: AbortSignal.timeout(2500) });
        if (response.status === 404) return;
        if (!response.ok) throw new Error(`HTTP ${response.status}`);
        const spec = await response.json();
        const [texture, top] = await Promise.all([
            loadImage("/scene/texture.png"), loadImage("/scene/top.png"),
        ]);
        if (session !== serverSession) return;
        for (const input of [sliceHeight, sliceValue]) {
            input.min = spec.min_z;
            input.max = spec.max_z;
            input.step = spec.step_z;
            input.value = "0.150";
        }
        scene = { spec, texture, top };
        sceneError = "";
        redraw();
    } catch {
        if (session !== serverSession) return;
        sceneError = "场地图层加载失败";
        redraw();
        setTimeout(() => {
            if (session === serverSession) sceneRequested = false;
        }, 5000);
    }
}

function resetScene(session) {
    serverSession = session;
    scene = slice = null;
    sceneError = sliceStatus = "";
    sceneRequested = false;
    sliceRequest += 1;
    clearTimeout(sliceTimer);
    showOccupancy.checked = false;
    setView("top");
}

function setView(mode) {
    view = mode;
    topView.setAttribute("aria-pressed", String(mode === "top"));
    sliceView.setAttribute("aria-pressed", String(mode === "slice"));
}

function selectSlice(height, syncNumber = true) {
    const { min_z: min, max_z: max, step_z: step } = scene.spec;
    const z = Math.min(max, Math.max(min, Math.round(height / step) * step)).toFixed(3);
    sliceHeight.value = z;
    if (syncNumber) sliceValue.value = z;
    setView("slice");
    sliceStatus = "正在生成剖面";
    slice = null;
    redraw();
    const request = ++sliceRequest;
    clearTimeout(sliceTimer);
    sliceTimer = setTimeout(async () => {
        try {
            const image = await loadImage(`/scene/slice.png?z=${z}`);
            if (request !== sliceRequest) return;
            slice = image;
            sliceStatus = "";
        } catch {
            if (request !== sliceRequest) return;
            sliceStatus = "剖面加载失败";
        }
        redraw();
    }, 100);
}

topView.addEventListener("click", () => {
    setView("top");
    redraw();
});
sliceView.addEventListener("click", () => selectSlice(sliceHeight.valueAsNumber));
sliceHeight.addEventListener("input", () => selectSlice(sliceHeight.valueAsNumber));
sliceValue.addEventListener("input", () => {
    if (sliceValue.value !== "" && sliceValue.validity.valid) {
        selectSlice(sliceValue.valueAsNumber, false);
    }
});
sliceValue.addEventListener("change", () => {
    const height = sliceValue.valueAsNumber;
    if (height === sliceHeight.valueAsNumber) sliceValue.value = height.toFixed(3);
    else selectSlice(Number.isFinite(height) ? height : sliceHeight.valueAsNumber);
});
showOccupancy.addEventListener("change", redraw);

function goalDraft() {
    return {
        x: goalX.valueAsNumber,
        y: goalY.valueAsNumber,
        yaw: goalYaw.valueAsNumber * Math.PI / 180,
    };
}

function renderControls() {
    const task = snapshot?.task;
    const run = snapshot?.acceptance;
    const mapCurrent = grid !== null && grid.revision === snapshot?.map_revision;
    const interactive = Boolean(snapshot?.control_ready && mapCurrent && !sending && !snapshot.task_busy && run?.state !== "running");
    const draftMatches = task?.state === "previewed"
        && Object.entries(goalDraft()).every(([key, value]) => value === task.target[key]);
    previewButton.disabled = !interactive;
    canvas.dataset.selectable = String(interactive);
    executeButton.disabled = !interactive || !draftMatches || task.map_revision !== grid.revision;
    cancelButton.disabled = sending || !snapshot?.allow_control || !task || task.state === "cancelling" || !(snapshot.task_busy || task.state === "previewed");
    fillA3Button.disabled = !snapshot?.a3_goal;
    for (const button of testButtons) {
        button.disabled = sending || !snapshot?.allow_control || snapshot.task_busy || run?.state === "running"
            || (button.dataset.check === "a3" && !snapshot.control_ready);
    }
    const distance = task?.distance_remaining;
    taskStatus.textContent = task?.state === "previewed" && !draftMatches
        ? "目标已编辑，请重新预览"
        : task ? `${task.detail}${distance == null ? "" : ` · 剩余 ${distance.toFixed(2)} m`}` : "暂无导航任务";
    testStatus.textContent = run
        ? `${run.check} · ${run.state === "running" ? "执行中" : `${run.state === "passed" ? "通过" : "失败"} · 退出码 ${run.exit_code}`}`
        : "暂无验收结果";
    testOutput.hidden = !run?.output;
    testOutput.textContent = run?.output ?? "";
}

async function sendCommand(route, payload) {
    if (sending) return;
    sending = true;
    commandError.textContent = "";
    renderControls();
    try {
        const response = await fetch(route, {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify(payload),
            signal: AbortSignal.timeout(3500),
        });
        const result = await response.json();
        if (!response.ok) throw new Error(result.error ?? `HTTP ${response.status}`);
        await refreshState();
    } catch (error) {
        commandError.textContent = error.message;
    } finally {
        sending = false;
        renderControls();
    }
}

function preview() {
    if (previewButton.disabled || !goalForm.reportValidity()) return;
    sendCommand("/api/goal/preview", {
        ...goalDraft(),
        map_revision: grid.revision,
    });
}

goalForm.addEventListener("input", renderControls);
goalForm.addEventListener("submit", event => {
    event.preventDefault();
    preview();
});
canvas.addEventListener("click", event => {
    if (previewButton.disabled) return;
    const point = clickPoint(grid, event);
    if (!point) return;
    goalX.value = point.x.toFixed(3);
    goalY.value = point.y.toFixed(3);
    preview();
});
fillA3Button.addEventListener("click", () => {
    const { x, y, yaw } = snapshot.a3_goal;
    goalX.value = x;
    goalY.value = y;
    goalYaw.value = yaw * 180 / Math.PI;
    renderControls();
});
executeButton.addEventListener("click", () => {
    if (!executeButton.disabled) sendCommand("/api/goal/execute", {
        task_id: snapshot.task.id, map_revision: grid.revision,
    });
});
cancelButton.addEventListener("click", () => sendCommand("/api/goal/cancel", { task_id: snapshot.task.id }));
for (const button of testButtons) {
    button.addEventListener("click", () => {
        if (button.dataset.check === "a3" && !window.confirm("开始穿隧道验收？仿真底盘将移动。")) return;
        sendCommand("/api/test/start", { check: button.dataset.check });
    });
}

function renderChecks(snapshot) {
    const rows = Object.entries(checkLabels).map(([key, label]) => {
        const { level, detail } = snapshot[key];
        const row = document.createElement("div");
        row.className = "check";
        const title = document.createElement("dt");
        setStatus(title, label, level);
        const value = document.createElement("dd");
        value.textContent = detail;
        row.append(title, value);
        return row;
    });
    checks.replaceChildren(...rows);
}

async function readJson(path, allowMissing = false) {
    const response = await fetch(path, { signal: AbortSignal.timeout(2500) });
    if (allowMissing && response.status === 503) {
        return null;
    }
    if (!response.ok) {
        throw new Error(`HTTP ${response.status}`);
    }
    return response.json();
}

async function refreshState() {
    const request = ++stateRequest;
    try {
        const state = await readJson("/api/state");
        if (request !== stateRequest) return;
        let replacement = grid;
        if (state.map_revision === null) {
            replacement = null;
        } else if (state.map_revision !== grid?.revision) {
            // 两次请求之间地图可能更新，等下一次轮询再处理不匹配的版本。
            replacement = await readJson("/api/map", true);
            if (request !== stateRequest) return;
            if (replacement?.revision !== state.map_revision) replacement = null;
        }
        if (serverSession !== state.session_id) resetScene(state.session_id);
        if (!sceneRequested) {
            sceneRequested = true;
            loadScene(serverSession);
        }
        if (replacement !== grid) {
            grid = replacement;
            if (grid !== null) buildRaster(grid);
        }
        setStatus(connection, "已连接", "ready");
        namespace.textContent = state.namespace;
        setStatus(readiness, state.ready ? "导航链已就绪" : "等待依赖就绪", state.ready ? "ready" : "waiting");
        renderChecks(state.checks);

        mapEmpty.textContent = "等待导航地图";
        snapshot = state;
        renderControls();
        drawMap(state.pose, state.checks.map_server.level !== "ready", state);
    } catch {
        if (request !== stateRequest) return;
        setStatus(connection, "连接中断，正在重试", "waiting");
        setStatus(readiness, "等待状态更新", "waiting");
        checks.replaceChildren();
        mapEmpty.textContent = "等待重新连接";
        snapshot = null;
        renderControls();
        drawMap(null, true);
    }
}

async function refresh() {
    await refreshState();
    setTimeout(refresh, 1000);
}

refresh();
