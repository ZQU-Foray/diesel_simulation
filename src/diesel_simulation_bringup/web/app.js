"use strict";

const canvas = document.querySelector("#map");
const context = canvas.getContext("2d");
const raster = document.createElement("canvas");
const rasterContext = raster.getContext("2d");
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

function setStatus(element, text, level) {
    element.dataset.level = level;
    if (element.textContent !== text) {
        element.textContent = text;
    }
}

function buildRaster(map) {
    raster.width = map.width;
    raster.height = map.height;
    const image = rasterContext.createImageData(map.width, map.height);
    for (let y = 0; y < map.height; y += 1) {
        // OccupancyGrid 的原点在左下角，画布的原点在左上角。
        const canvasRow = map.height - 1 - y;
        for (let x = 0; x < map.width; x += 1) {
            const cell = map.cells[y * map.width + x];
            const pixel = 4 * (canvasRow * map.width + x);
            if (cell < 0) {
                image.data.set([130, 146, 158, 255], pixel);
            } else {
                const shade = 245 - Math.round(212 * Math.min(100, cell) / 100);
                image.data.set([shade, shade, shade, 255], pixel);
            }
        }
    }
    rasterContext.putImageData(image, 0, 0);
    canvas.width = map.width;
    canvas.height = map.height;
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

function drawMap(pose, cached = false, state = {}) {
    canvas.hidden = grid === null;
    mapEmpty.hidden = grid !== null;
    const position = pose === null
        ? null
        : `(${pose.x.toFixed(2)}, ${pose.y.toFixed(2)}) m · ${Math.round(pose.yaw * 180 / Math.PI)}°`;
    poseLabel.textContent = position ?? "机器人位姿暂不可用";
    if (grid === null) {
        mapMeta.textContent = "—";
        return;
    }

    context.drawImage(raster, 0, 0);
    mapMeta.textContent = `${grid.frame} · ${grid.resolution.toFixed(3)} m/格${cached ? " · 缓存地图" : ""}`;
    if (state.tunnel_rect) {
        const [x0, x1, y0, y1] = state.tunnel_rect;
        drawLine([[x0, y0], [x1, y0], [x1, y1], [x0, y1], [x0, y0]], "#8b5cf6", 1.4);
    }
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

function renderControls() {
    const task = snapshot?.task;
    const run = snapshot?.acceptance;
    const mapCurrent = grid !== null && grid.revision === snapshot?.map_revision;
    const interactive = Boolean(snapshot?.control_ready && mapCurrent && !sending && !snapshot.task_busy && run?.state !== "running");
    previewButton.disabled = !interactive;
    canvas.dataset.selectable = String(interactive);
    executeButton.disabled = !interactive || task?.state !== "previewed" || task.map_revision !== grid.revision;
    cancelButton.disabled = sending || !snapshot?.allow_control || !task || task.state === "cancelling" || !(snapshot.task_busy || task.state === "previewed");
    fillA3Button.disabled = !snapshot?.a3_goal;
    for (const button of testButtons) {
        button.disabled = sending || !snapshot?.allow_control || snapshot.task_busy || run?.state === "running"
            || (button.dataset.check === "a3" && !snapshot.control_ready);
    }
    const distance = task?.distance_remaining;
    taskStatus.textContent = task
        ? `${task.detail}${distance == null ? "" : ` · 剩余 ${distance.toFixed(2)} m`}`
        : "暂无导航任务";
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
        snapshot = await readJson("/api/state");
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
        x: goalX.valueAsNumber,
        y: goalY.valueAsNumber,
        yaw: goalYaw.valueAsNumber * Math.PI / 180,
        map_revision: grid.revision,
    });
}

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
});
executeButton.addEventListener("click", () => sendCommand("/api/goal/execute", {
    task_id: snapshot.task.id, map_revision: grid.revision,
}));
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

async function refresh() {
    try {
        const state = await readJson("/api/state");
        setStatus(connection, "已连接", "ready");
        namespace.textContent = state.namespace;
        setStatus(readiness, state.ready ? "导航链已就绪" : "等待依赖就绪", state.ready ? "ready" : "waiting");
        renderChecks(state.checks);

        if (state.map_revision === null) {
            grid = null;
        } else if (state.map_revision !== grid?.revision) {
            // 两次请求之间地图可能更新。版本一致时才叠加位姿，
            // 否则等下一次轮询重新获取。
            const replacement = await readJson("/api/map", true);
            grid = replacement?.revision === state.map_revision ? replacement : null;
            if (grid !== null) {
                buildRaster(grid);
            }
        }
        mapEmpty.textContent = "等待导航地图";
        snapshot = state;
        renderControls();
        drawMap(state.pose, state.checks.map_server.level !== "ready", state);
    } catch {
        setStatus(connection, "连接中断，正在重试", "waiting");
        setStatus(readiness, "等待状态更新", "waiting");
        checks.replaceChildren();
        mapEmpty.textContent = "等待重新连接";
        snapshot = null;
        renderControls();
        drawMap(null, true);
    } finally {
        setTimeout(refresh, 1000);
    }
}

refresh();
