import asyncio
import json
import threading

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import Twist, Vector3
from sensor_msgs.msg import Range
from std_msgs.msg import Float32, Int16

from contextlib import asynccontextmanager
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse
import uvicorn

_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)

_loop: asyncio.AbstractEventLoop | None = None
_connected_clients: set[asyncio.Queue] = set()


async def _broadcast(payload: str) -> None:
    dead = set()
    for q in _connected_clients:
        try:
            q.put_nowait(payload)
        except asyncio.QueueFull:
            dead.add(q)
    _connected_clients.difference_update(dead)


def _push(payload: str) -> None:
    if _loop is not None and _loop.is_running():
        asyncio.run_coroutine_threadsafe(_broadcast(payload), _loop)


class DashboardNode(Node):
    def __init__(self) -> None:
        super().__init__('dashboard_node')
        self.create_subscription(Vector3, '/gaze/iris',         self._on_iris,       _QOS)
        self.create_subscription(Float32, '/gaze/confidence',   self._on_confidence, _QOS)
        self.create_subscription(Int16,   '/sparki/head_cmd',   self._on_head_cmd,   _QOS)
        self.create_subscription(Twist,   '/intent/drive',      self._on_intent,     _QOS)
        self.create_subscription(Range,   '/sparki/ultrasonic', self._on_ultrasonic, _QOS)
        self.create_subscription(Twist,   '/cmd_vel',           self._on_cmd_vel,    _QOS)

    def _on_iris(self, msg: Vector3) -> None:
        _push(json.dumps({'topic': '/gaze/iris', 'x': msg.x, 'y': msg.y}))

    def _on_confidence(self, msg: Float32) -> None:
        _push(json.dumps({'topic': '/gaze/confidence', 'data': msg.data}))

    def _on_head_cmd(self, msg: Int16) -> None:
        _push(json.dumps({'topic': '/sparki/head_cmd', 'data': int(msg.data)}))

    def _on_intent(self, msg: Twist) -> None:
        _push(json.dumps({'topic': '/intent/drive', 'linear_x': msg.linear.x, 'angular_z': msg.angular.z}))

    def _on_ultrasonic(self, msg: Range) -> None:
        _push(json.dumps({'topic': '/sparki/ultrasonic', 'range': msg.range}))

    def _on_cmd_vel(self, msg: Twist) -> None:
        _push(json.dumps({'topic': '/cmd_vel', 'linear_x': msg.linear.x, 'angular_z': msg.angular.z}))


@asynccontextmanager
async def _lifespan(app: FastAPI):
    global _loop
    _loop = asyncio.get_running_loop()
    yield
    _loop = None


app = FastAPI(lifespan=_lifespan)


@app.get('/')
async def index() -> HTMLResponse:
    return HTMLResponse(DASHBOARD_HTML)


@app.websocket('/ws')
async def ws_endpoint(ws: WebSocket) -> None:
    await ws.accept()
    q: asyncio.Queue = asyncio.Queue(maxsize=20)
    _connected_clients.add(q)
    try:
        while True:
            msg = await q.get()
            await ws.send_text(msg)
    except (WebSocketDisconnect, Exception):
        pass
    finally:
        _connected_clients.discard(q)


def _ros_thread(node: DashboardNode, executor: SingleThreadedExecutor) -> None:
    executor.add_node(node)
    executor.spin()
    executor.remove_node(node)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DashboardNode()
    executor = SingleThreadedExecutor()

    ros_thread = threading.Thread(target=_ros_thread, args=(node, executor), daemon=True)
    ros_thread.start()

    try:
        uvicorn.run(app, host='0.0.0.0', port=8765, log_level='warning')
    finally:
        executor.shutdown(timeout_sec=1.0)
        node.destroy_node()
        rclpy.shutdown()


DASHBOARD_HTML = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>sparki-gaze debug</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body {
    background: #0f1117;
    color: #e0e0e0;
    font-family: 'Courier New', monospace;
    font-size: 13px;
    padding: 16px;
  }
  h1 {
    color: #7ecfff;
    font-size: 15px;
    letter-spacing: 2px;
    margin-bottom: 12px;
    text-transform: uppercase;
  }
  #status {
    display: inline-block;
    padding: 2px 8px;
    border-radius: 3px;
    font-size: 11px;
    margin-left: 10px;
    background: #333;
    color: #aaa;
  }
  #status.connected { background: #1a3a1a; color: #4caf50; }
  #status.disconnected { background: #3a1a1a; color: #ef5350; }
  .grid {
    display: grid;
    grid-template-columns: repeat(3, 1fr);
    gap: 12px;
    max-width: 900px;
  }
  @media (max-width: 680px) {
    .grid { grid-template-columns: repeat(2, 1fr); }
  }
  .card {
    background: #181c24;
    border: 1px solid #2a2f3d;
    border-radius: 6px;
    padding: 12px;
    position: relative;
    transition: border-color 0.3s;
  }
  .card.stale {
    opacity: 0.35;
    border-color: #333;
  }
  .card-title {
    font-size: 10px;
    color: #7ecfff;
    letter-spacing: 1px;
    text-transform: uppercase;
    margin-bottom: 8px;
  }
  .card-body {
    display: flex;
    flex-direction: column;
    align-items: center;
    gap: 6px;
  }
  canvas { display: block; }
  .badge {
    width: 100%;
    text-align: center;
    padding: 18px 0;
    border-radius: 4px;
    font-size: 20px;
    font-weight: bold;
    letter-spacing: 2px;
    transition: background 0.2s, color 0.2s;
  }
  .badge.face-yes { background: #1a3a1a; color: #4caf50; }
  .badge.face-no  { background: #3a1a1a; color: #ef5350; }
  .range-box {
    width: 100%;
    text-align: center;
    padding: 14px 0;
    border-radius: 4px;
    font-size: 26px;
    font-weight: bold;
    transition: background 0.2s;
  }
  .range-box.safe    { background: #1a3a1a; color: #4caf50; }
  .range-box.caution { background: #3a2a0a; color: #ffb300; }
  .range-box.danger  { background: #3a1a1a; color: #ef5350; }
  .range-label {
    font-size: 11px;
    color: #888;
  }
  .bar-wrap {
    width: 100%;
  }
  .bar-label {
    display: flex;
    justify-content: space-between;
    font-size: 10px;
    color: #888;
    margin-bottom: 2px;
  }
  .bar-track {
    width: 100%;
    height: 14px;
    background: #252b38;
    border-radius: 2px;
    position: relative;
    overflow: hidden;
  }
  .bar-fill {
    position: absolute;
    top: 0;
    height: 100%;
    border-radius: 2px;
    transition: width 0.08s, left 0.08s;
  }
  .bar-fill.pos { background: #4caf50; }
  .bar-fill.neg { background: #ef5350; }
  .bar-center {
    position: absolute;
    top: 0;
    left: 50%;
    width: 1px;
    height: 100%;
    background: #444;
  }
  .num { font-size: 11px; color: #aaa; }
</style>
</head>
<body>
<h1>sparki-gaze <span id="status" class="disconnected">disconnected</span></h1>
<div class="grid">

  <!-- /gaze/iris -->
  <div class="card stale" id="card-iris">
    <div class="card-title">/gaze/iris</div>
    <div class="card-body">
      <canvas id="cvs-iris" width="180" height="180"></canvas>
      <span class="num" id="num-iris">x=-- y=--</span>
    </div>
  </div>

  <!-- /gaze/confidence -->
  <div class="card stale" id="card-conf">
    <div class="card-title">/gaze/confidence</div>
    <div class="card-body">
      <div class="badge face-no" id="badge-conf">NO FACE</div>
    </div>
  </div>

  <!-- /sparki/head_cmd -->
  <div class="card stale" id="card-head">
    <div class="card-title">/sparki/head_cmd</div>
    <div class="card-body">
      <canvas id="cvs-head" width="180" height="110"></canvas>
      <span class="num" id="num-head">--&deg;</span>
    </div>
  </div>

  <!-- /intent/drive -->
  <div class="card stale" id="card-intent">
    <div class="card-title">/intent/drive</div>
    <div class="card-body" style="width:100%">
      <div class="bar-wrap">
        <div class="bar-label"><span>linear.x</span><span id="num-intent-lx">--</span></div>
        <div class="bar-track"><div class="bar-center"></div><div class="bar-fill" id="bar-intent-lx"></div></div>
      </div>
      <div class="bar-wrap">
        <div class="bar-label"><span>angular.z</span><span id="num-intent-az">--</span></div>
        <div class="bar-track"><div class="bar-center"></div><div class="bar-fill" id="bar-intent-az"></div></div>
      </div>
    </div>
  </div>

  <!-- /sparki/ultrasonic -->
  <div class="card stale" id="card-us">
    <div class="card-title">/sparki/ultrasonic</div>
    <div class="card-body">
      <div class="range-box safe" id="range-box">--</div>
      <span class="range-label">green &gt;0.30 m &nbsp;|&nbsp; yellow &ge;0.12 m &nbsp;|&nbsp; red &lt;0.12 m</span>
    </div>
  </div>

  <!-- /cmd_vel -->
  <div class="card stale" id="card-cmd">
    <div class="card-title">/cmd_vel</div>
    <div class="card-body" style="width:100%">
      <div class="bar-wrap">
        <div class="bar-label"><span>linear.x</span><span id="num-cmd-lx">--</span></div>
        <div class="bar-track"><div class="bar-center"></div><div class="bar-fill" id="bar-cmd-lx"></div></div>
      </div>
      <div class="bar-wrap">
        <div class="bar-label"><span>angular.z</span><span id="num-cmd-az">--</span></div>
        <div class="bar-track"><div class="bar-center"></div><div class="bar-fill" id="bar-cmd-az"></div></div>
      </div>
    </div>
  </div>

</div>

<script>
const lastUpdate = {};
const staleMs = 2000;

// ── Gaze canvas ──────────────────────────────────────────────────────────────
const irisCtx = document.getElementById('cvs-iris').getContext('2d');
let irisConf = 0;

function drawIris(x, y) {
  const W = 180, H = 180;
  irisCtx.clearRect(0, 0, W, H);
  // background
  irisCtx.fillStyle = '#252b38';
  irisCtx.fillRect(0, 0, W, H);
  // grid lines
  irisCtx.strokeStyle = '#333';
  irisCtx.lineWidth = 1;
  irisCtx.beginPath(); irisCtx.moveTo(W/2, 0); irisCtx.lineTo(W/2, H); irisCtx.stroke();
  irisCtx.beginPath(); irisCtx.moveTo(0, H/2); irisCtx.lineTo(W, H/2); irisCtx.stroke();
  // crosshair at (x,y)
  const px = x * W, py = y * H;
  const color = irisConf >= 0.5 ? '#4caf50' : '#ef5350';
  irisCtx.strokeStyle = color;
  irisCtx.lineWidth = 1;
  irisCtx.beginPath(); irisCtx.moveTo(px, 0); irisCtx.lineTo(px, H); irisCtx.stroke();
  irisCtx.beginPath(); irisCtx.moveTo(0, py); irisCtx.lineTo(W, py); irisCtx.stroke();
  // dot
  irisCtx.beginPath();
  irisCtx.arc(px, py, 5, 0, Math.PI * 2);
  irisCtx.fillStyle = color;
  irisCtx.fill();
}
drawIris(0.5, 0.5);

// ── Head servo gauge ─────────────────────────────────────────────────────────
const headCtx = document.getElementById('cvs-head').getContext('2d');

function drawHead(deg) {
  const W = 180, H = 110;
  const cx = W / 2, cy = H - 10, r = 75;
  headCtx.clearRect(0, 0, W, H);
  headCtx.fillStyle = '#252b38';
  headCtx.fillRect(0, 0, W, H);

  // arc background (−90° to +90° mapped to π..0 in canvas coords)
  headCtx.beginPath();
  headCtx.arc(cx, cy, r, Math.PI, 0, false);
  headCtx.strokeStyle = '#333';
  headCtx.lineWidth = 8;
  headCtx.stroke();

  // colored arc up to current angle
  const normAngle = -deg / 90; // −1..1 → left..right
  const startRad = Math.PI;
  const endRad   = Math.PI - (deg + 90) / 180 * Math.PI;
  headCtx.beginPath();
  headCtx.arc(cx, cy, r, Math.PI, endRad, deg < 0);
  headCtx.strokeStyle = '#7ecfff';
  headCtx.lineWidth = 8;
  headCtx.stroke();

  // indicator line
  const rad = (Math.PI) - (deg + 90) / 180 * Math.PI;
  headCtx.beginPath();
  headCtx.moveTo(cx, cy);
  headCtx.lineTo(cx + Math.cos(rad) * (r - 4), cy - Math.sin(rad) * (r - 4));
  headCtx.strokeStyle = '#fff';
  headCtx.lineWidth = 2;
  headCtx.stroke();

  // tick labels
  headCtx.fillStyle = '#666';
  headCtx.font = '10px Courier New';
  headCtx.textAlign = 'center';
  headCtx.fillText('-90', cx - r - 4, cy + 12);
  headCtx.fillText('+90', cx + r + 4, cy + 12);
  headCtx.fillText('0',   cx,          cy - r - 4);
}
drawHead(0);

// ── Twist bar helper ─────────────────────────────────────────────────────────
function setBar(barId, numId, value, range) {
  const pct = Math.max(-1, Math.min(1, value / range)); // −1..1
  const bar = document.getElementById(barId);
  const num = document.getElementById(numId);
  if (pct >= 0) {
    bar.style.left  = '50%';
    bar.style.width = (pct * 50) + '%';
    bar.className   = 'bar-fill pos';
  } else {
    bar.style.left  = (50 + pct * 50) + '%';
    bar.style.width = (-pct * 50) + '%';
    bar.className   = 'bar-fill neg';
  }
  num.textContent = value.toFixed(3);
}

// ── Message dispatcher ───────────────────────────────────────────────────────
function dispatch(msg) {
  const topic = msg.topic;
  lastUpdate[topic] = Date.now();
  const card = {
    '/gaze/iris':         'card-iris',
    '/gaze/confidence':   'card-conf',
    '/sparki/head_cmd':   'card-head',
    '/intent/drive':      'card-intent',
    '/sparki/ultrasonic': 'card-us',
    '/cmd_vel':           'card-cmd',
  }[topic];
  if (card) document.getElementById(card).classList.remove('stale');

  switch (topic) {
    case '/gaze/iris':
      irisConf = irisConf; // use last known confidence
      drawIris(msg.x, msg.y);
      document.getElementById('num-iris').textContent =
        'x=' + msg.x.toFixed(3) + '  y=' + msg.y.toFixed(3);
      break;

    case '/gaze/confidence':
      irisConf = msg.data;
      const badge = document.getElementById('badge-conf');
      if (msg.data >= 0.5) {
        badge.textContent = 'FACE';
        badge.className   = 'badge face-yes';
      } else {
        badge.textContent = 'NO FACE';
        badge.className   = 'badge face-no';
      }
      break;

    case '/sparki/head_cmd':
      drawHead(msg.data);
      document.getElementById('num-head').textContent = msg.data + '°';
      break;

    case '/intent/drive':
      setBar('bar-intent-lx', 'num-intent-lx', msg.linear_x,  1.0);
      setBar('bar-intent-az', 'num-intent-az', msg.angular_z, 1.5);
      break;

    case '/sparki/ultrasonic': {
      const m = msg.range;
      const box = document.getElementById('range-box');
      box.textContent = m.toFixed(2) + ' m';
      box.className   = 'range-box ' + (m < 0.12 ? 'danger' : m < 0.30 ? 'caution' : 'safe');
      break;
    }

    case '/cmd_vel':
      setBar('bar-cmd-lx', 'num-cmd-lx', msg.linear_x,  1.0);
      setBar('bar-cmd-az', 'num-cmd-az', msg.angular_z, 1.5);
      break;
  }
}

// ── Staleness checker ────────────────────────────────────────────────────────
setInterval(() => {
  const now = Date.now();
  const cards = {
    '/gaze/iris':         'card-iris',
    '/gaze/confidence':   'card-conf',
    '/sparki/head_cmd':   'card-head',
    '/intent/drive':      'card-intent',
    '/sparki/ultrasonic': 'card-us',
    '/cmd_vel':           'card-cmd',
  };
  for (const [topic, cardId] of Object.entries(cards)) {
    const card = document.getElementById(cardId);
    if (!lastUpdate[topic] || now - lastUpdate[topic] > staleMs) {
      card.classList.add('stale');
    }
  }
}, 200);

// ── WebSocket ────────────────────────────────────────────────────────────────
function connect() {
  const statusEl = document.getElementById('status');
  const ws = new WebSocket('ws://' + location.host + '/ws');
  ws.onopen    = () => { statusEl.textContent = 'connected'; statusEl.className = 'connected'; };
  ws.onmessage = (e) => dispatch(JSON.parse(e.data));
  ws.onclose   = () => { statusEl.textContent = 'disconnected'; statusEl.className = 'disconnected'; setTimeout(connect, 1500); };
  ws.onerror   = () => ws.close();
}
connect();
</script>
</body>
</html>
"""
