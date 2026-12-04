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
const checkLabels = {
    clock: "仿真时钟",
    map: "导航栅格",
    localization: "定位",
    tf: "导航 TF",
    map_server: "地图服务",
    planner_server: "规划器",
    controller_server: "控制器",
    bt_navigator: "导航器",
    action: "导航 Action",
};

let grid = null;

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

function drawMap(pose, cached = false) {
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
        setStatus(connection, "已连接 WSL", "ready");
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
        drawMap(state.pose, state.checks.map_server.level !== "ready");
    } catch {
        setStatus(connection, "连接中断，正在重试", "waiting");
        setStatus(readiness, "等待状态更新", "waiting");
        checks.replaceChildren();
        mapEmpty.textContent = "等待重新连接";
        drawMap(null, true);
    } finally {
        setTimeout(refresh, 1000);
    }
}

refresh();
