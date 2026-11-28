#include "roomba_web.h"

#include <ArduinoJson.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <WiFi.h>
#include <cstring>

#include "roomba_config.h"

namespace {

WebServer httpServer(80);
WebSocketsServer webSocket(81);
WebCommandHandler gCommandHandler = nullptr;

const char INDEX_HTML[] PROGMEM = R"HTML(
<!doctype html>
<html lang="es">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>Control Roomba</title>
  <style>
    :root{color-scheme:dark;font-family:system-ui,sans-serif;background:#101820;color:#f4f7fa}
    body{max-width:680px;margin:0 auto;padding:20px}
    h1{font-size:1.6rem;margin-bottom:6px}
    .muted{color:#aab8c2}
    .grid{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:12px;margin:20px 0}
    .card,button{border:1px solid #344955;border-radius:14px;background:#1d2b34;color:inherit}
    .card{padding:16px}
    .value{font-size:1.8rem;font-variant-numeric:tabular-nums}
    .unit{color:#aab8c2;font-size:.9rem}
    button{min-height:58px;padding:12px;font-size:1rem;font-weight:650;touch-action:manipulation}
    button:disabled{opacity:.45}
    .stop{background:#762d37;border-color:#a84754}
    .forward{background:#17634a;border-color:#278667}
    #status{min-height:1.5em;margin:12px 0}
    .power-card{margin-top:-8px}
    .power-header{display:flex;justify-content:space-between;align-items:center}
    input[type=range]{width:100%;margin:16px 0 6px;accent-color:#278667}
    h2{font-size:1.2rem;margin:0 0 8px}
    .map-card{margin-top:16px}
    .map-toolbar{display:flex;flex-wrap:wrap;gap:8px;margin:12px 0}
    .map-toolbar button,.map-toolbar select,.map-actions button{min-height:42px}
    .map-toolbar button[aria-pressed=true]{border-color:#69d5a5;background:#17634a}
    .map-grid{display:grid;grid-template-columns:repeat(6,minmax(0,1fr));gap:6px}
    .map-cell{min-width:0;min-height:0;aspect-ratio:1;padding:2px;font-size:.8rem}
    .map-cell.obstacle{background:#762d37;border-color:#a84754}
    .map-cell.start{background:#17634a;border-color:#69d5a5}
    .map-cell.waypoint{background:#664d16;border-color:#c49c38}
    .map-cell.path{background:#176080;border-color:#35a4d1}
    .map-cell.traversed{background:#80551d;border-color:#d59542}
    .map-cell.robot{background:#713e91;border-color:#c08ce5;box-shadow:0 0 0 2px #e6c6ff inset}
    .map-actions{display:flex;flex-wrap:wrap;gap:8px;margin-top:12px}
    #routeInfo{min-height:1.5em;margin:10px 0 0}
    @media(max-width:420px){body{padding:14px}.grid{gap:8px}.card{padding:12px}}
  </style>
</head>
<body>
  <h1>Control del robot</h1>
  <div id="connection" class="muted">Conectando...</div>
  <div class="grid">
    <div class="card"><div>RPM izquierda</div><div id="rpmL" class="value">--</div></div>
    <div class="card"><div>RPM derecha</div><div id="rpmR" class="value">--</div></div>
    <div class="card"><div>Ángulo (rumbo)</div><div><span id="angle" class="value">--</span><span class="unit"> °</span></div></div>
    <div class="card"><div>Giro actual</div><div><span id="rate" class="value">--</span><span class="unit"> °/s</span></div></div>
  </div>
  <div class="grid">
    <button id="advance" class="forward" data-action="advance">Avanzar 50 cm</button>
    <button class="stop" data-action="stop">PARAR</button>
    <button data-action="turn_left_90">Girar izquierda 90°</button>
    <button data-action="turn_right_90">Girar derecha 90°</button>
    <button data-action="turn_right_180">Girar derecha 180°</button>
  </div>
  <div class="card power-card">
    <div class="power-header">
      <label for="motorPower">Potencia máxima de motores</label>
      <output id="powerValue">94%</output>
    </div>
    <input id="motorPower" type="range" min="0.5625" max="0.9375"
      step="0.005" value="0.9375">
    <div class="unit">Limita el PWM de ambas ruedas durante el movimiento.</div>
  </div>
  <section class="card map-card" aria-labelledby="mapTitle">
    <h2 id="mapTitle">Planificador de ruta 6×6</h2>
    <div class="muted">Selecciona una herramienta y marca las celdas. Los puntos se visitan en el orden numerado. Cada paso cuesta 1; UCS y BFS encuentran rutas óptimas equivalentes, mientras DFS no garantiza la más corta.</div>
    <div class="map-toolbar" aria-label="Herramientas del mapa">
      <button id="modeObstacle" type="button" aria-pressed="true">Obstáculo</button>
      <button id="modeStart" type="button" aria-pressed="false">Inicio</button>
      <button id="modeWaypoint" type="button" aria-pressed="false">Punto de ruta</button>
      <label for="startHeading">Orientación inicial</label>
      <select id="startHeading">
        <option value="N">Norte ↑</option>
        <option value="E">Este →</option>
        <option value="S">Sur ↓</option>
        <option value="W">Oeste ←</option>
      </select>
      <label for="algorithm">Algoritmo</label>
      <select id="algorithm">
        <option value="astar">A*</option>
        <option value="bfs">BFS</option>
        <option value="ucs">UCS</option>
        <option value="dfs">DFS</option>
      </select>
    </div>
    <div id="mapGrid" class="map-grid" role="grid" aria-label="Matriz de 6 por 6"></div>
    <div class="map-actions">
      <button id="calculateRoute" type="button">Calcular trayectoria</button>
      <button id="executeRoute" type="button" disabled>Ejecutar ruta</button>
      <button id="clearMap" type="button">Limpiar mapa</button>
    </div>
    <div id="routeInfo" class="muted" role="status">Marca la posición inicial y al menos un punto de ruta.</div>
    <div id="robotPoseInfo" class="unit" role="status">Posición y orientación por encoders: esperando telemetría.</div>
    <div class="unit">Los obstáculos se marcan manualmente; no se requieren sensores de obstáculos. Para ejecutar, se usan encoders para avanzar y el MPU6050 para girar.</div>
    <div class="unit">El marcador y la trayectoria recorrida se estiman solo con ambos encoders; el deslizamiento puede causar deriva. La flecha muestra el rumbo calculado por odometría, no por la IMU.</div>
    <div class="unit">Mantén despejado el recorrido y supervisa el robot durante la ejecución.</div>
    <div class="unit">Antes de ejecutar, coloca el robot en la celda de inicio y alinéalo con la orientación seleccionada.</div>
  </section>
  <div id="status" role="status" class="muted">Esperando conexión.</div>
  <script>
    const connection = document.querySelector("#connection");
    const status = document.querySelector("#status");
    const buttons = [...document.querySelectorAll("button[data-action]")];
    const motorPower = document.querySelector("#motorPower");
    const powerValue = document.querySelector("#powerValue");
    const mapGrid = document.querySelector("#mapGrid");
    const routeInfo = document.querySelector("#routeInfo");
    const robotPoseInfo = document.querySelector("#robotPoseInfo");
    const executeRouteButton = document.querySelector("#executeRoute");
    const startHeading = document.querySelector("#startHeading");
    const algorithmSelect = document.querySelector("#algorithm");
    const mapControls = [...document.querySelectorAll(
      "#modeObstacle, #modeStart, #modeWaypoint, #startHeading, #algorithm, #calculateRoute, #clearMap"
    )];
    const mapCells = [];
    let socket;
    let retryTimer;
    let mapMode = "obstacle";
    let startCell = null;
    let waypoints = [];
    let obstacles = new Set();
    let plannedPath = [];
    let traversedCells = new Set();
    let robotCell = null;
    let robotHeadingDeg = 90;
    let routePose = null;
    let latestEncoderPose = null;
    let routeQueue = [];
    let routeExecuting = false;
    let imuReady = false;
    let advanceMeters = 0.5;
    let routeFinalHeading = "N";
    const directions = [
      {name:"N", row:-1, col:0},
      {name:"E", row:0, col:1},
      {name:"S", row:1, col:0},
      {name:"W", row:0, col:-1}
    ];

    function cellKey(cell) {
      return `${cell.row},${cell.col}`;
    }

    function setRouteInfo(message, ok) {
      routeInfo.textContent = message;
      routeInfo.style.color = ok ? "#69d5a5" : "#ff9292";
    }

    function headingDegrees(heading) {
      return ({N:90, E:0, S:-90, W:180})[heading];
    }

    function orientationArrow(degrees) {
      const index = Math.round(((degrees % 360) + 360) % 360 / 90) % 4;
      return ["→", "↑", "←", "↓"][index];
    }

    function updateControlState() {
      buttons.forEach(button => {
        if (button.dataset.action === "stop") return;
        const isTurn = button.dataset.action.startsWith("turn_");
        button.disabled = routeExecuting || (isTurn && !imuReady);
      });
      mapControls.forEach(control => control.disabled = routeExecuting);
      mapCells.forEach(({button}) => button.disabled = routeExecuting);
      executeRouteButton.disabled =
        routeExecuting || !imuReady || !plannedPath.length ||
        !latestEncoderPose || !socket || socket.readyState !== WebSocket.OPEN;
    }

    function clearPlannedPath() {
      plannedPath = [];
      renderMap();
      executeRouteButton.disabled = true;
    }

    function renderMap() {
      const startKey = startCell ? cellKey(startCell) : "";
      const waypointOrder = new Map(waypoints.map((cell, index) => [cellKey(cell), index + 1]));
      const pathKeys = new Set(plannedPath.map(cellKey));
      const robotKey = robotCell ? cellKey(robotCell) : "";
      mapCells.forEach(({button, row, col}) => {
        const key = `${row},${col}`;
        button.className = "map-cell";
        button.textContent = "";
        let label = `Fila ${row + 1}, columna ${col + 1}`;
        if (obstacles.has(key)) {
          button.classList.add("obstacle");
          button.textContent = "X";
          label += ", obstáculo";
        } else if (key === startKey) {
          button.classList.add("start");
          button.textContent = "I";
          label += ", inicio";
        } else if (waypointOrder.has(key)) {
          button.classList.add("waypoint");
          button.textContent = String(waypointOrder.get(key));
          label += `, punto ${waypointOrder.get(key)}`;
        } else if (pathKeys.has(key)) {
          button.classList.add("path");
          button.textContent = "*";
          label += ", trayectoria";
        }
        if (traversedCells.has(key)) button.classList.add("traversed");
        if (key === robotKey) {
          button.classList.add("robot");
          button.textContent = orientationArrow(robotHeadingDeg);
          label += ", robot, orientación estimada por encoders";
        }
        button.setAttribute("aria-label", label);
      });
    }

    function updateEncoderPose(data) {
      if (!data.encoderOdomReady) {
        latestEncoderPose = null;
        robotPoseInfo.textContent = "Odometría no disponible: se requieren ambos encoders.";
        if (routeExecuting) {
          stopRoute("Ruta detenida: se perdió la odometría de los encoders.");
          send("stop");
        }
        updateControlState();
        return;
      }

      latestEncoderPose = {
        x: data.encoderX,
        y: data.encoderY,
        yaw: data.encoderYaw
      };
      if (!routePose) {
        updateControlState();
        return;
      }

      const offset = routePose.mapHeadingRad - routePose.baseYaw;
      const dx = latestEncoderPose.x - routePose.baseX;
      const dy = latestEncoderPose.y - routePose.baseY;
      const mapX = dx * Math.cos(offset) - dy * Math.sin(offset);
      const mapY = dx * Math.sin(offset) + dy * Math.cos(offset);
      const col = Math.round(routePose.startCol + mapX / advanceMeters);
      const row = Math.round(routePose.startRow - mapY / advanceMeters);
      robotHeadingDeg = (latestEncoderPose.yaw + offset) * 180 / Math.PI;

      if (row >= 0 && row < 6 && col >= 0 && col < 6) {
        robotCell = {row, col};
        traversedCells.add(cellKey(robotCell));
        robotPoseInfo.textContent =
          `Posición estimada: fila ${row + 1}, columna ${col + 1} | orientación ${orientationArrow(robotHeadingDeg)} (${robotHeadingDeg.toFixed(0)}°), por encoders.`;
      } else {
        robotCell = null;
        robotPoseInfo.textContent =
          `Posición estimada fuera de la matriz (${row + 1}, ${col + 1}); revisa la calibración.`;
      }
      renderMap();
      updateControlState();
    }

    function selectMapCell(row, col) {
      const cell = {row, col};
      const key = cellKey(cell);
      const waypointIndex = waypoints.findIndex(point => cellKey(point) === key);
      if (mapMode === "obstacle" &&
          (key === (startCell && cellKey(startCell)) || waypointIndex !== -1)) {
        setRouteInfo("Quita primero el inicio o el punto de ruta antes de marcar esa celda como obstáculo.", false);
        return;
      }
      if (mapMode !== "obstacle" && obstacles.has(key)) {
        setRouteInfo("Quita primero el obstáculo para seleccionar esa celda.", false);
        return;
      }
      clearPlannedPath();
      if (mapMode === "obstacle") {
        if (obstacles.has(key)) obstacles.delete(key);
        else obstacles.add(key);
      } else if (mapMode === "start") {
        if (waypointIndex !== -1) {
          setRouteInfo("Esa celda ya es un punto de ruta.", false);
          return;
        }
        startCell = cell;
        routePose = null;
        robotCell = cell;
        robotHeadingDeg = headingDegrees(startHeading.value);
        traversedCells = new Set([key]);
      } else if (key === (startCell && cellKey(startCell))) {
        setRouteInfo("El inicio no puede ser también un punto de ruta.", false);
        return;
      } else if (waypointIndex !== -1) {
        waypoints.splice(waypointIndex, 1);
      } else {
        waypoints.push(cell);
      }
      renderMap();
      setRouteInfo("Mapa actualizado. Calcula la trayectoria cuando termines de marcar las celdas.", true);
    }

    for (let row = 0; row < 6; row++) {
      for (let col = 0; col < 6; col++) {
        const button = document.createElement("button");
        button.type = "button";
        button.className = "map-cell";
        button.setAttribute("role", "gridcell");
        button.addEventListener("click", () => selectMapCell(row, col));
        mapGrid.appendChild(button);
        mapCells.push({button, row, col});
      }
    }

    function setMapMode(mode, buttonId) {
      mapMode = mode;
      ["modeObstacle", "modeStart", "modeWaypoint"].forEach(id => {
        document.querySelector(`#${id}`).setAttribute("aria-pressed", String(id === buttonId));
      });
    }

    document.querySelector("#modeObstacle").addEventListener("click", () => setMapMode("obstacle", "modeObstacle"));
    document.querySelector("#modeStart").addEventListener("click", () => setMapMode("start", "modeStart"));
    document.querySelector("#modeWaypoint").addEventListener("click", () => setMapMode("waypoint", "modeWaypoint"));

    function findPath(start, goal, algorithm) {
      const startKey = cellKey(start);
      const goalKey = cellKey(goal);
      const parents = new Map([[startKey, null]]);
      const makePath = key => {
        const path = [];
        while (key !== null) {
          const [row, col] = key.split(",").map(Number);
          path.push({row, col});
          key = parents.get(key);
        }
        return path.reverse();
      };
      const neighbors = key => {
        const [row, col] = key.split(",").map(Number);
        return directions.map(direction => ({
          row: row + direction.row,
          col: col + direction.col
        })).filter(cell =>
          cell.row >= 0 && cell.row < 6 && cell.col >= 0 && cell.col < 6 &&
          !obstacles.has(cellKey(cell))
        );
      };
        
      if (algorithm === "bfs" || algorithm === "dfs") {
        const pending = [startKey];
        const visited = new Set([startKey]);
        while (pending.length) {
          const current = algorithm === "bfs" ? pending.shift() : pending.pop();
          if (current === goalKey) return makePath(current);
          let nextCells = neighbors(current);
          if (algorithm === "dfs") nextCells = nextCells.reverse();
          nextCells.forEach(next => {
            const key = cellKey(next);
            if (!visited.has(key)) {
              visited.add(key);
              parents.set(key, current);
              pending.push(key);
            }
          });
        }
        return null;
      }

      const costs = new Map([[startKey, 0]]);
      const heuristic = key => {
        const [row, col] = key.split(",").map(Number);
        return Math.abs(row - goal.row) + Math.abs(col - goal.col);
      };
      const frontier = [{
        key:startKey,
        cost:0,
        priority:algorithm === "astar" ? heuristic(startKey) : 0
      }];
      while (frontier.length) {
        frontier.sort((a, b) => a.priority - b.priority);
        const current = frontier.shift();
        const currentCost = costs.get(current.key);
        if (current.cost !== currentCost) continue;
        if (current.key === goalKey) return makePath(current.key);
        neighbors(current.key).forEach(next => {
          const key = cellKey(next);
          const nextCost = currentCost + 1;
          if (!costs.has(key) || nextCost < costs.get(key)) {
            costs.set(key, nextCost);
            parents.set(key, current.key);
            frontier.push({
              key,
              cost:nextCost,
              priority: nextCost + (algorithm === "astar" ? heuristic(key) : 0)
            });
          }
        });
      }
      return null;
    }

    function calculateRoute() {
      clearPlannedPath();
      if (!startCell) {
        setRouteInfo("Selecciona la posición inicial.", false);
        return;
      }
      if (!waypoints.length) {
        setRouteInfo("Marca al menos un punto de ruta.", false);
        return;
      }
      const algorithm = algorithmSelect.value;
      const route = [startCell];
      let segmentStart = startCell;
      for (let index = 0; index < waypoints.length; index++) {
        const segment = findPath(segmentStart, waypoints[index], algorithm);
        if (!segment) {
          setRouteInfo(`No hay ruta al punto ${index + 1}; revisa los obstáculos.`, false);
          return;
        }
        route.push(...segment.slice(1));
        segmentStart = waypoints[index];
      }
      plannedPath = route;
      renderMap();
      const steps = route.length - 1;
      setRouteInfo(`${algorithmSelect.options[algorithmSelect.selectedIndex].text}: ${steps} pasos (${(steps * advanceMeters).toFixed(2)} m).`, true);
      updateControlState();
    }

    function actionsForRoute() {
      const headingIndex = {N:0, E:1, S:2, W:3};
      let facing = startHeading.value;
      const actions = [];
      for (let index = 1; index < plannedPath.length; index++) {
        const rowDelta = plannedPath[index].row - plannedPath[index - 1].row;
        const colDelta = plannedPath[index].col - plannedPath[index - 1].col;
        const target = rowDelta === -1 ? "N" : rowDelta === 1 ? "S" : colDelta === 1 ? "E" : "W";
        const turn = (headingIndex[target] - headingIndex[facing] + 4) % 4;
        if (turn === 1) actions.push("turn_right_90");
        else if (turn === 2) actions.push("turn_right_180");
        else if (turn === 3) actions.push("turn_left_90");
        actions.push("advance");
        facing = target;
      }
      routeFinalHeading = facing;
      return actions;
    }

    function stopRoute(message) {
      routeExecuting = false;
      routeQueue = [];
      startCell = null;
      clearPlannedPath();
      updateControlState();
      if (message) setRouteInfo(message, false);
    }

    function runNextRouteAction() {
      if (!routeExecuting) return;
      if (!routeQueue.length) {
        startCell = plannedPath[plannedPath.length - 1];
        waypoints = [];
        startHeading.value = routeFinalHeading;
        routeExecuting = false;
        clearPlannedPath();
        renderMap();
        updateControlState();
        setRouteInfo("Ruta completada. El inicio y la orientación se actualizaron al destino final.", true);
        return;
      }
      if (!send(routeQueue.shift())) {
        stopRoute("Se perdió la conexión; la ruta fue interrumpida.");
      }
    }

    function executeRoute() {
      if (!imuReady || !latestEncoderPose || plannedPath.length < 2) return;
      routePose = {
        startRow: startCell.row,
        startCol: startCell.col,
        baseX: latestEncoderPose.x,
        baseY: latestEncoderPose.y,
        baseYaw: latestEncoderPose.yaw,
        mapHeadingRad: headingDegrees(startHeading.value) * Math.PI / 180
      };
      robotCell = {row:startCell.row, col:startCell.col};
      robotHeadingDeg = headingDegrees(startHeading.value);
      traversedCells = new Set([cellKey(robotCell)]);
      renderMap();
      routeQueue = actionsForRoute();
      if (!routeQueue.length) return;
      routeExecuting = true;
      updateControlState();
      setRouteInfo(`Ejecutando ruta: ${plannedPath.length - 1} pasos.`, true);
      runNextRouteAction();
    }

    document.querySelector("#calculateRoute").addEventListener("click", calculateRoute);
    executeRouteButton.addEventListener("click", executeRoute);
    document.querySelector("#clearMap").addEventListener("click", () => {
      obstacles = new Set();
      startCell = null;
      waypoints = [];
      routePose = null;
      robotCell = null;
      traversedCells.clear();
      clearPlannedPath();
      renderMap();
      robotPoseInfo.textContent = "Posición y orientación por encoders: esperando nueva ruta.";
      setRouteInfo("Mapa limpio. Marca la posición inicial y los puntos de ruta.", true);
    });
    function invalidateRoute() {
      clearPlannedPath();
      setRouteInfo("La trayectoria cambió; vuelve a calcularla.", true);
    }
    startHeading.addEventListener("change", invalidateRoute);
    algorithmSelect.addEventListener("change", invalidateRoute);

    function updatePowerValue() {
      powerValue.textContent = `${Math.round(Number(motorPower.value) * 100)}%`;
    }

    function connect() {
      socket = new WebSocket(`ws://${location.hostname}:81/`);
      socket.onopen = () => {
        connection.textContent = "Conectado";
        connection.style.color = "#69d5a5";
        status.textContent = "Listo.";
        updateControlState();
      };
      socket.onclose = () => {
        connection.textContent = "Desconectado";
        connection.style.color = "#ff9292";
        status.textContent = "Se perdió la conexión; el movimiento se detiene.";
        if (routeExecuting) stopRoute("Conexión perdida; la ruta fue interrumpida.");
        updateControlState();
        clearTimeout(retryTimer);
        retryTimer = setTimeout(connect, 1200);
      };
      socket.onerror = () => socket.close();
      socket.onmessage = event => {
        let data;
        try { data = JSON.parse(event.data); } catch { return; }
        if (data.type === "status") {
          status.textContent = data.message;
          status.style.color = data.ok ? "#69d5a5" : "#ff9292";
          if (routeExecuting) {
            if (data.message === "Comando iniciado." ||
                data.message === "Potencia máxima actualizada.") return;
            if (!data.ok) {
              stopRoute(`Ruta detenida: ${data.message}`);
            } else if (data.message === "Avance completado." ||
                       data.message === "Giro completado.") {
              setTimeout(runNextRouteAction, 150);
            } else {
              stopRoute(`Ruta interrumpida: ${data.message}`);
            }
          }
          return;
        }
        if (data.type !== "telemetry") return;
        updateEncoderPose(data);
        document.querySelector("#rpmL").textContent = data.rpmL.toFixed(1);
        document.querySelector("#rpmR").textContent = data.rpmR.toFixed(1);
        document.querySelector("#angle").textContent = data.angle.toFixed(1);
        document.querySelector("#rate").textContent = data.rate.toFixed(1);
        document.querySelector("#advance").textContent =
          `Avanzar ${(data.advanceMeters * 100).toFixed(0)} cm`;
        advanceMeters = data.advanceMeters;
        motorPower.min = data.motorPowerMin;
        motorPower.max = data.motorPowerMax;
        if (document.activeElement !== motorPower) {
          motorPower.value = data.motorPowerLimit;
          updatePowerValue();
        }
        imuReady = data.imuReady;
        updateControlState();
        if (!data.imuReady) status.textContent = "MPU6050 no calibrado: giros precisos deshabilitados.";
      };
    }

    function send(action, value) {
      if (!socket || socket.readyState !== WebSocket.OPEN) return false;
      const request = {cmd: action};
      if (value !== undefined) request.value = value;
      socket.send(JSON.stringify(request));
      return true;
    }

    buttons.forEach(button => {
      button.addEventListener("click", () => {
        if (button.dataset.action === "stop" && routeExecuting) {
          stopRoute("Ruta detenida manualmente.");
        } else if (button.dataset.action !== "stop") {
          startCell = null;
            routePose = null;
            robotCell = null;
            traversedCells.clear();
          clearPlannedPath();
          renderMap();
            robotPoseInfo.textContent = "Movimiento manual: vuelve a marcar el inicio para actualizar la pose.";
          setRouteInfo("Movimiento manual: selecciona de nuevo la posición inicial antes de planificar.", false);
        }
        send(button.dataset.action);
      });
    });
    motorPower.addEventListener("input", () => {
      updatePowerValue();
      send("set_motor_power", Number(motorPower.value));
    });
    renderMap();
    connect();
  </script>
</body>
</html>
)HTML";

bool decodeAction(const char *name, WebAction &action) {
  if (strcmp(name, "stop") == 0) {
    action = WebAction::Stop;
  } else if (strcmp(name, "advance") == 0) {
    action = WebAction::Advance;
  } else if (strcmp(name, "turn_left_90") == 0) {
    action = WebAction::TurnLeft90;
  } else if (strcmp(name, "turn_right_90") == 0) {
    action = WebAction::TurnRight90;
  } else if (strcmp(name, "turn_right_180") == 0) {
    action = WebAction::TurnRight180;
  } else if (strcmp(name, "set_motor_power") == 0) {
    action = WebAction::SetMotorPower;
  } else {
    return false;
  }
  return true;
}

void onWebSocketEvent(uint8_t client, WStype_t type, uint8_t *payload,
                      size_t length) {
  if (type == WStype_DISCONNECTED) {
    if (gCommandHandler != nullptr) gCommandHandler(WebAction::Stop, 0.0f);
    return;
  }
  if (type != WStype_TEXT) return;

  JsonDocument request;
  if (deserializeJson(request, payload, length)) {
    webSocket.sendTXT(client, "{\"type\":\"status\",\"ok\":false,\"message\":\"Comando JSON inválido.\"}");
    return;
  }

  const char *name = request["cmd"] | "";
  WebAction action;
  if (!decodeAction(name, action)) {
    webSocket.sendTXT(client, "{\"type\":\"status\",\"ok\":false,\"message\":\"Comando desconocido.\"}");
    return;
  }

  float value = 0.0f;
  if (action == WebAction::SetMotorPower) {
    if (!request["value"].is<float>()) {
      webSocket.sendTXT(client, "{\"type\":\"status\",\"ok\":false,\"message\":\"Valor de potencia inválido.\"}");
      return;
    }
    value = request["value"].as<float>();
  }

  const bool accepted = gCommandHandler != nullptr &&
                       gCommandHandler(action, value);
  const char *message =
      action == WebAction::SetMotorPower
          ? (accepted ? "Potencia máxima actualizada."
                      : "Potencia fuera del rango permitido.")
          : (accepted ? "Comando iniciado."
                      : "Comando no disponible; revisa sensores y conexión.");
  sendWebStatus(message, accepted);
}

}  // namespace

bool initWebSocketServer(WebCommandHandler commandHandler) {
  gCommandHandler = commandHandler;
  WiFi.mode(WIFI_AP);
  if (!WiFi.softAP(AP_SSID, AP_PASSWORD)) return false;

  httpServer.on("/", HTTP_GET, []() {
    httpServer.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
  });
  httpServer.onNotFound([]() { httpServer.send(404, "text/plain", "No encontrado"); });
  httpServer.begin();

  webSocket.begin();
  webSocket.onEvent(onWebSocketEvent);
  webSocket.enableHeartbeat(5000, 2000, 2);
  return true;
}

void serviceWebSocket() {
  httpServer.handleClient();
  webSocket.loop();
}

void handleWebSocketClients(float rpmL, float rpmR, float gyroRate,
                            float odomYaw, float fusedYaw, float realL,
                            float realR, float dutyL, float dutyR,
                            bool imuReady, bool motionActive,
                            float motorPowerLimit, float encoderX,
                            float encoderY, float encoderYaw,
                            bool encoderOdomReady) {
  if (webSocket.connectedClients() == 0) return;

  JsonDocument telemetry;
  telemetry["type"] = "telemetry";
  telemetry["rpmL"] = rpmL;
  telemetry["rpmR"] = rpmR;
  telemetry["angle"] = fusedYaw;
  telemetry["rate"] = gyroRate;
  telemetry["odomYaw"] = odomYaw;
  telemetry["realL"] = realL;
  telemetry["realR"] = realR;
  telemetry["dutyL"] = dutyL;
  telemetry["dutyR"] = dutyR;
  telemetry["imuReady"] = imuReady;
  telemetry["motionActive"] = motionActive;
  telemetry["advanceMeters"] = WEB_ADVANCE_DISTANCE_M;
  telemetry["motorPowerLimit"] = motorPowerLimit;
  telemetry["motorPowerMin"] = MOTOR_MIN_START_DUTY * MOTOR_MAX_DUTY;
  telemetry["motorPowerMax"] = MOTOR_MAX_DUTY;
  telemetry["encoderX"] = encoderX;
  telemetry["encoderY"] = encoderY;
  telemetry["encoderYaw"] = encoderYaw;
  telemetry["encoderOdomReady"] = encoderOdomReady;

  char payload[512];
  const size_t length = serializeJson(telemetry, payload, sizeof(payload));
  webSocket.broadcastTXT(payload, length);
}

void sendWebStatus(const char *message, bool ok) {
  JsonDocument status;
  status["type"] = "status";
  status["ok"] = ok;
  status["message"] = message;

  char payload[160];
  const size_t length = serializeJson(status, payload, sizeof(payload));
  webSocket.broadcastTXT(payload, length);
}
