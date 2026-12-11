const API_BASE = "http://127.0.0.1:5000";

const canvas = document.getElementById("mapCanvas");
const ctx = canvas.getContext("2d");

const datasetSelect = document.getElementById("datasetSelect");
const modeSelect = document.getElementById("modeSelect");
const algoSelect = document.getElementById("algoSelect");
const weightControl = document.getElementById("weightControl");
const weightSlider = document.getElementById("weightSlider");
const weightValue = document.getElementById("weightValue");
const engineSelect = document.getElementById("engineSelect");

const runBtn = document.getElementById("runBtn");
const sampleBtn = document.getElementById("sampleBtn");
const clearBtn = document.getElementById("clearBtn");

const statusBadge = document.getElementById("statusBadge");
const metricCost = document.getElementById("metricCost");
const metricExpanded = document.getElementById("metricExpanded");
const metricExpandedLabel = document.getElementById("metricExpandedLabel");
const metricPyTime = document.getElementById("metricPyTime");
const metricRsTime = document.getElementById("metricRsTime");
const metricSummary = document.getElementById("metricSummary");
const selectedList = document.getElementById("selectedList");
const hoverCoords = document.getElementById("hoverCoords");

let currentGraph = null;
let screenCoords = {};
let selectedStops = [];
let hoveredNode = null;
let exploredNodes = new Set();
let routePath = [];
let tourOrder = [];
let animTimer = null;

function setStatus(text, color) {
    statusBadge.textContent = text;
    statusBadge.style.backgroundColor = color;
}

function stopAnimation() {
    if (animTimer !== null) {
        clearInterval(animTimer);
        animTimer = null;
    }
}

function updateWeightVisibility() {
    if (algoSelect.value === "weighted_astar") {
        weightControl.style.display = "block";
    } else {
        weightControl.style.display = "none";
    }
}

function updateMetricLabel() {
    if (modeSelect.value === "tour") {
        metricExpandedLabel.textContent = "2-Opt Iterations";
    } else {
        metricExpandedLabel.textContent = "Nodes Expanded";
    }
}

function resetMetrics(message) {
    metricCost.textContent = "--";
    metricExpanded.textContent = "--";
    metricPyTime.textContent = "--";
    metricRsTime.textContent = "--";
    if (message) {
        metricSummary.textContent = message;
    }
}

function updateSelectionLabel() {
    if (selectedStops.length === 0) {
        selectedList.textContent = "Selected Nodes: None";
        return;
    }

    if (modeSelect.value === "single") {
        if (selectedStops.length === 1) {
            selectedList.textContent = "Start: Node " + selectedStops[0] + " (click a 2nd node for Goal)";
        } else {
            selectedList.textContent = "Start: Node " + selectedStops[0] + " -> Goal: Node " + selectedStops[1];
        }
    } else {
        selectedList.textContent = "Depot & Stops (" + selectedStops.length + "): " + selectedStops.join(" -> ");
    }
}

function projectCoordinates(nodes) {
    const ids = Object.keys(nodes);
    let minX = Infinity;
    let maxX = -Infinity;
    let minY = Infinity;
    let maxY = -Infinity;

    for (let i = 0; i < ids.length; i++) {
        const pt = nodes[ids[i]];
        if (pt[0] < minX) minX = pt[0];
        if (pt[0] > maxX) maxX = pt[0];
        if (pt[1] < minY) minY = pt[1];
        if (pt[1] > maxY) maxY = pt[1];
    }

    const pad = 40;
    const spanX = Math.max(maxX - minX, 1);
    const spanY = Math.max(maxY - minY, 1);
    const usableW = canvas.width - 2 * pad;
    const usableH = canvas.height - 2 * pad;

    const projected = {};
    for (let i = 0; i < ids.length; i++) {
        const id = ids[i];
        const pt = nodes[id];
        const px = pad + ((pt[0] - minX) / spanX) * usableW;
        const py = canvas.height - pad - ((pt[1] - minY) / spanY) * usableH;
        projected[id] = { x: px, y: py };
    }
    return projected;
}

function drawMap() {
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    if (!currentGraph) {
        return;
    }

    const nodeIds = Object.keys(currentGraph.nodes);
    const nodeCount = nodeIds.length;
    let baseRadius = 4.5;
    let edgeWidth = 1.0;

    if (nodeCount > 500) {
        baseRadius = 2.0;
        edgeWidth = 0.5;
    } else if (nodeCount > 100) {
        baseRadius = 2.8;
        edgeWidth = 0.7;
    }

    // 1. Draw background road edges
    ctx.strokeStyle = "#cbd5e1";
    ctx.lineWidth = edgeWidth;
    ctx.beginPath();
    for (let i = 0; i < currentGraph.edges.length; i++) {
        const edge = currentGraph.edges[i];
        const p1 = screenCoords[edge[0]];
        const p2 = screenCoords[edge[1]];
        if (p1 && p2) {
            ctx.moveTo(p1.x, p1.y);
            ctx.lineTo(p2.x, p2.y);
        }
    }
    ctx.stroke();

    // 2. Draw base graph nodes
    ctx.fillStyle = "#64748b";
    for (let i = 0; i < nodeIds.length; i++) {
        const p = screenCoords[nodeIds[i]];
        ctx.beginPath();
        ctx.arc(p.x, p.y, baseRadius, 0, Math.PI * 2);
        ctx.fill();
    }

    // 3. Draw explored frontier nodes
    if (exploredNodes.size > 0) {
        ctx.fillStyle = "#f59e0b";
        exploredNodes.forEach(function (id) {
            const p = screenCoords[id];
            if (p) {
                ctx.beginPath();
                ctx.arc(p.x, p.y, baseRadius + 1.8, 0, Math.PI * 2);
                ctx.fill();
            }
        });
    }

    // 4. Draw final computed route path
    if (routePath.length >= 2) {
        ctx.strokeStyle = "#16a34a";
        ctx.lineWidth = 3.2;
        ctx.lineJoin = "round";
        ctx.lineCap = "round";
        ctx.beginPath();
        const first = screenCoords[routePath[0]];
        ctx.moveTo(first.x, first.y);
        for (let i = 1; i < routePath.length; i++) {
            const pt = screenCoords[routePath[i]];
            ctx.lineTo(pt.x, pt.y);
        }
        ctx.stroke();
    }

    // 5. Draw selected depot and stops (use optimized tourOrder if available)
    let displayStops = selectedStops;
    if (tourOrder.length > 0) {
        displayStops = tourOrder;
    }

    for (let i = 0; i < displayStops.length; i++) {
        const id = displayStops[i];
        const p = screenCoords[id];
        if (!p) continue;

        if (i === 0) {
            ctx.fillStyle = "#0f172a";
            ctx.fillRect(p.x - 7, p.y - 7, 14, 14);
            ctx.strokeStyle = "#ffffff";
            ctx.lineWidth = 1.5;
            ctx.strokeRect(p.x - 7, p.y - 7, 14, 14);
        } else {
            ctx.fillStyle = "#dc2626";
            ctx.beginPath();
            ctx.arc(p.x, p.y, 7, 0, Math.PI * 2);
            ctx.fill();
            ctx.strokeStyle = "#ffffff";
            ctx.lineWidth = 1.5;
            ctx.stroke();
        }

        ctx.fillStyle = "#0f172a";
        ctx.font = "bold 11px Segoe UI, sans-serif";
        let label = String(i);
        if (modeSelect.value === "single") {
            if (i === 0) {
                label = "S";
            } else {
                label = "G";
            }
        } else if (i === 0) {
            label = "D";
        }
        ctx.fillText(label, p.x + 9, p.y - 6);
    }

    // 6. Draw hover highlight ring
    if (hoveredNode && screenCoords[hoveredNode]) {
        const hp = screenCoords[hoveredNode];
        ctx.strokeStyle = "#2563eb";
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.arc(hp.x, hp.y, baseRadius + 5, 0, Math.PI * 2);
        ctx.stroke();
    }
}

function getCanvasPoint(event) {
    const rect = canvas.getBoundingClientRect();
    const scaleX = canvas.width / rect.width;
    const scaleY = canvas.height / rect.height;
    return {
        x: (event.clientX - rect.left) * scaleX,
        y: (event.clientY - rect.top) * scaleY
    };
}

function findNearestNode(mx, my, maxDist) {
    if (!currentGraph) return null;
    const ids = Object.keys(screenCoords);
    let closestId = null;
    let bestDist = maxDist;

    for (let i = 0; i < ids.length; i++) {
        const id = ids[i];
        const p = screenCoords[id];
        const d = Math.hypot(p.x - mx, p.y - my);
        if (d < bestDist) {
            bestDist = d;
            closestId = id;
        }
    }
    return closestId;
}

async function loadDataset(datasetName) {
    stopAnimation();
    setStatus("Loading...", "#d97706");
    try {
        const response = await fetch(API_BASE + "/api/graph/" + datasetName);
        if (!response.ok) {
            throw new Error("HTTP " + response.status);
        }
        currentGraph = await response.json();
        screenCoords = projectCoordinates(currentGraph.nodes);
        selectedStops = [];
        exploredNodes = new Set();
        routePath = [];
        tourOrder = [];
        updateSelectionLabel();
        resetMetrics("Loaded " + Object.keys(currentGraph.nodes).length + " nodes. Click nodes or press Load Sample Stops.");
        drawMap();
        setStatus("Ready", "#16a34a");
    } catch (err) {
        setStatus("API Offline", "#dc2626");
        metricSummary.textContent = "Cannot connect to Flask server at " + API_BASE + ". Start app.py first.";
    }
}

function loadSampleStops() {
    if (!currentGraph) return;
    stopAnimation();
    exploredNodes = new Set();
    routePath = [];
    tourOrder = [];

    const ids = Object.keys(currentGraph.nodes).sort(function (a, b) {
        return Number(a) - Number(b);
    });

    if (modeSelect.value === "single") {
        let startId = ids[0];
        let goalId = ids[0];
        let minSum = Infinity;
        let maxSum = -Infinity;

        for (let i = 0; i < ids.length; i++) {
            const id = ids[i];
            const pt = currentGraph.nodes[id];
            const s = pt[0] + pt[1];
            if (s < minSum) {
                minSum = s;
                startId = id;
            }
            if (s > maxSum) {
                maxSum = s;
                goalId = id;
            }
        }
        selectedStops = [startId, goalId];
    } else {
        const step = Math.max(1, Math.floor(ids.length / 8));
        selectedStops = [];
        for (let i = 0; i < 8; i++) {
            const id = ids[(i * step) % ids.length];
            if (!selectedStops.includes(id)) {
                selectedStops.push(id);
            }
        }
    }

    updateSelectionLabel();
    resetMetrics("Sample nodes loaded. Click Run Optimizer to compute the route.");
    drawMap();
}

function animateSearchAndDraw(exploredOrder, finalPath) {
    stopAnimation();
    exploredNodes = new Set();
    routePath = [];

    if (!exploredOrder || exploredOrder.length === 0) {
        if (finalPath) {
            routePath = finalPath;
        } else {
            routePath = [];
        }
        drawMap();
        return;
    }

    let index = 0;
    const total = exploredOrder.length;
    const batchSize = Math.max(1, Math.ceil(total / 45));

    animTimer = setInterval(function () {
        const end = Math.min(index + batchSize, total);
        for (let i = index; i < end; i++) {
            exploredNodes.add(exploredOrder[i]);
        }
        index = end;
        drawMap();

        if (index >= total) {
            stopAnimation();
            if (finalPath) {
                routePath = finalPath;
            } else {
                routePath = [];
            }
            drawMap();
        }
    }, 20);
}

async function runOptimizer() {
    if (!currentGraph) return;
    if (selectedStops.length < 2) {
        metricSummary.textContent = "Select at least 2 nodes on the map (or click Load Sample Stops).";
        return;
    }

    stopAnimation();
    setStatus("Running...", "#2563eb");

    const body = {
        dataset: datasetSelect.value,
        mode: modeSelect.value,
        algorithm: algoSelect.value,
        weight: parseFloat(weightSlider.value),
        engine: engineSelect.value,
        stops: selectedStops
    };

    try {
        const response = await fetch(API_BASE + "/api/route", {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify(body)
        });
        const data = await response.json();

        if (!response.ok) {
            setStatus("Error", "#dc2626");
            metricSummary.textContent = data.error || "Request failed.";
            return;
        }

        if (data.cost !== null && data.cost !== undefined) {
            metricCost.textContent = data.cost.toFixed(2);
        } else {
            metricCost.textContent = "--";
        }

        if (data.nodes_expanded !== null && data.nodes_expanded !== undefined) {
            metricExpanded.textContent = String(data.nodes_expanded);
        } else {
            metricExpanded.textContent = String(data.iterations);
        }

        if (data.py_time_ms !== null && data.py_time_ms !== undefined) {
            metricPyTime.textContent = data.py_time_ms.toFixed(3) + " ms";
        } else {
            metricPyTime.textContent = "--";
        }

        if (data.rs_time_ms !== null && data.rs_time_ms !== undefined) {
            metricRsTime.textContent = data.rs_time_ms.toFixed(3) + " ms";
        } else {
            metricRsTime.textContent = "--";
        }

        metricSummary.textContent = data.summary;

        if (data.mode === "tour" && data.tour_order) {
            tourOrder = data.tour_order;
        } else {
            tourOrder = [];
        }

        animateSearchAndDraw(data.explored_order, data.path);
        setStatus("Done", "#16a34a");
    } catch (err) {
        setStatus("Error", "#dc2626");
        metricSummary.textContent = "Failed to reach Flask backend. Confirm python app.py is running.";
    }
}

// Event Listeners
canvas.addEventListener("mousemove", function (event) {
    const pt = getCanvasPoint(event);
    const hit = findNearestNode(pt.x, pt.y, 14);
    if (hit !== hoveredNode) {
        hoveredNode = hit;
        if (hit && currentGraph) {
            const raw = currentGraph.nodes[hit];
            hoverCoords.textContent = "Node " + hit + " (" + raw[0] + ", " + raw[1] + ")";
        } else {
            hoverCoords.textContent = "Hover over a node to inspect ID";
        }
        drawMap();
    }
});

canvas.addEventListener("click", function (event) {
    const pt = getCanvasPoint(event);
    const hit = findNearestNode(pt.x, pt.y, 14);
    if (!hit) return;

    stopAnimation();
    exploredNodes = new Set();
    routePath = [];
    tourOrder = [];

    if (modeSelect.value === "single") {
        if (selectedStops.includes(hit)) {
            selectedStops = selectedStops.filter(function (id) { return id !== hit; });
        } else if (selectedStops.length >= 2) {
            selectedStops = [hit];
        } else {
            selectedStops.push(hit);
        }
    } else {
        if (selectedStops.includes(hit)) {
            selectedStops = selectedStops.filter(function (id) { return id !== hit; });
        } else if (selectedStops.length < 12) {
            selectedStops.push(hit);
        } else {
            metricSummary.textContent = "Maximum 12 delivery stops selected for interactive mode.";
        }
    }

    updateSelectionLabel();
    drawMap();
});

datasetSelect.addEventListener("change", function () {
    loadDataset(datasetSelect.value);
});

modeSelect.addEventListener("change", function () {
    stopAnimation();
    exploredNodes = new Set();
    routePath = [];
    tourOrder = [];
    if (modeSelect.value === "single" && selectedStops.length > 2) {
        selectedStops = selectedStops.slice(0, 2);
    }
    updateMetricLabel();
    updateSelectionLabel();
    resetMetrics("Mode switched. Select nodes or press Load Sample Stops.");
    drawMap();
});

algoSelect.addEventListener("change", updateWeightVisibility);

weightSlider.addEventListener("input", function () {
    weightValue.textContent = parseFloat(weightSlider.value).toFixed(1);
});

runBtn.addEventListener("click", runOptimizer);
sampleBtn.addEventListener("click", loadSampleStops);

clearBtn.addEventListener("click", function () {
    stopAnimation();
    selectedStops = [];
    exploredNodes = new Set();
    routePath = [];
    tourOrder = [];
    updateSelectionLabel();
    resetMetrics("Selection cleared. Click nodes on the map to begin.");
    drawMap();
});

// Initial bootstrap
updateWeightVisibility();
updateMetricLabel();
loadDataset(datasetSelect.value);
