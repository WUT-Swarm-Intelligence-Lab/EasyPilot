from __future__ import annotations

import json
import secrets
import webbrowser
from collections.abc import Iterator
from contextlib import contextmanager
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from threading import Event, Thread

from drone_control.drift_corrected import DriftTelemetry

PAGE = b"""<!doctype html>
<html lang="en">
<meta charset="utf-8">
<title>Live IMU flight path</title>
<style>
body { font: 16px system-ui; margin: 2rem auto; max-width: 720px; padding: 0 1rem; }
svg { width: 100%; aspect-ratio: 1; background: #f7f8fa; border: 1px solid #ccc; }
line, polyline { vector-effect: non-scaling-stroke; }
</style>
<h1>Live IMU flight path</h1>
<p>Blue: estimated path. Red: sent XY correction. Dashed green: firmware XY target. Axes in metres.</p>
<button id="start" type="button">Start flight</button>
<p id="status">Ready. Press Start flight to begin.</p>
<p id="feed-status"></p>
<svg id="plot" viewBox="-.2 -.2 .4 .4" role="img" aria-label="Estimated X/Y position, path, and correction">
  <defs>
    <marker id="arrow" viewBox="0 0 10 10" refX="9" refY="5" markerWidth=".015" markerHeight=".015"
            markerUnits="userSpaceOnUse" orient="auto">
      <path d="M0 0 L10 5 L0 10 Z" fill="#b42318"/>
    </marker>
    <marker id="firmwareArrow" viewBox="0 0 10 10" refX="9" refY="5" markerWidth=".015" markerHeight=".015"
            markerUnits="userSpaceOnUse" orient="auto">
      <path d="M0 0 L10 5 L0 10 Z" fill="#067647"/>
    </marker>
  </defs>
  <g transform="scale(1,-1)">
    <line id="xAxis" x1="-.2" x2=".2" y1="0" y2="0" stroke="#b0b0b0"/>
    <line id="yAxis" x1="0" x2="0" y1="-.2" y2=".2" stroke="#b0b0b0"/>
    <polyline id="trail" fill="none" stroke="#175cd3" stroke-width="2"/>
    <line id="correction" stroke="#b42318" stroke-width="2" marker-end="url(#arrow)" visibility="hidden"/>
    <line id="firmware" stroke="#067647" stroke-width="2" stroke-dasharray="6 5"
          marker-end="url(#firmwareArrow)" visibility="hidden"/>
    <circle id="position" r=".004" fill="#175cd3" visibility="hidden"/>
  </g>
</svg>
<script>
const element = id => document.getElementById(id);
const startButton = element('start');
const flightToken = '__FLIGHT_TOKEN__';
let starting = false;

function drawVector(id, x, y, vector) {
  const [dx, dy] = vector || [0, 0];
  const line = element(id);
  line.setAttribute('x1', x);
  line.setAttribute('y1', y);
  line.setAttribute('x2', x + dx);
  line.setAttribute('y2', y + dy);
  line.setAttribute('visibility', dx || dy ? 'visible' : 'hidden');
}

const formatXY = ([x, y]) => `(${x.toFixed(3)}, ${y.toFixed(3)}) m`;

function render({path, correction, firmwareCorrection, started}) {
  startButton.disabled = starting || started;
  if (!path.length) {
    if (started) element('status').textContent = 'Waiting for calibrated IMU telemetry.';
    return;
  }
  const [x, y] = path[path.length - 1];
  const [dx, dy] = correction;
  const [fx, fy] = firmwareCorrection || [0, 0];
  let extent = Math.max(.2, Math.abs(x + dx), Math.abs(y + dy), Math.abs(x + fx), Math.abs(y + fy));
  for (const [px, py] of path) extent = Math.max(extent, Math.abs(px), Math.abs(py));
  extent *= 1.1;

  element('plot').setAttribute('viewBox', `${-extent} ${-extent} ${2 * extent} ${2 * extent}`);
  element('xAxis').setAttribute('x1', -extent);
  element('xAxis').setAttribute('x2', extent);
  element('yAxis').setAttribute('y1', -extent);
  element('yAxis').setAttribute('y2', extent);
  element('trail').setAttribute('points', path.map(point => point.join(',')).join(' '));
  element('position').setAttribute('cx', x);
  element('position').setAttribute('cy', y);
  element('position').setAttribute('r', extent * .02);
  element('position').setAttribute('visibility', 'visible');
  drawVector('correction', x, y, correction);
  drawVector('firmware', x, y, firmwareCorrection);
  const firmwareText = firmwareCorrection ? formatXY(firmwareCorrection) : 'unavailable';
  element('status').textContent = `XY ${formatXY([x, y])} | sent ${formatXY(correction)} | firmware ${firmwareText}`;
}

async function update() {
  try {
    const response = await fetch('/telemetry', {cache: 'no-store'});
    if (!response.ok) throw new Error('Telemetry unavailable');
    render(await response.json());
    setTimeout(update, 50);
  } catch {
    startButton.disabled = true;
    element('feed-status').textContent = 'Live feed ended. Last readings shown.';
  }
}

async function startFlight() {
  starting = true;
  startButton.disabled = true;
  try {
    const response = await fetch('/start', {method: 'POST', headers: {'X-Flight-Token': flightToken}});
    if (!response.ok) throw new Error('Start request rejected');
    element('status').textContent = 'Starting flight. Keep the drone still for calibration.';
  } catch {
    starting = false;
    startButton.disabled = false;
    element('status').textContent = 'Could not start the flight.';
  }
}

startButton.addEventListener('click', startFlight);
update();
</script>
</html>"""


class FlightPlotHandler(BaseHTTPRequestHandler):
    server: FlightPlotServer

    def do_GET(self) -> None:
        if not self.valid_host():
            self.send_error(403)
            return
        if self.path == "/":
            page = PAGE.replace(b"__FLIGHT_TOKEN__", self.server.flight_token.encode())
            self.send_body(page, "text/html; charset=utf-8")
        elif self.path == "/telemetry":
            samples = self.server.samples[:]
            path = [(sample.imu.position.x, sample.imu.position.y) for sample in samples]
            correction = samples[-1].correction_waypoint if samples else None
            firmware_correction = samples[-1].firmware_correction if samples else None
            data = {
                "path": path,
                "correction": correction or (0.0, 0.0),
                "firmwareCorrection": firmware_correction,
                "started": self.server.start_requested.is_set(),
            }
            self.send_body(json.dumps(data).encode(), "application/json")
        else:
            self.send_error(404)

    def do_POST(self) -> None:
        token = self.headers.get("X-Flight-Token", "").encode("utf-8")
        if not self.valid_host() or not secrets.compare_digest(token, self.server.flight_token.encode()):
            self.send_error(403)
            return
        if self.path != "/start":
            self.send_error(404)
            return
        self.server.start_requested.set()
        self.send_body(b"{}", "application/json")

    def valid_host(self) -> bool:
        return self.headers.get("Host") == f"127.0.0.1:{self.server.server_port}"

    def send_body(self, body: bytes, content_type: str) -> None:
        try:
            self.send_response(200)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def log_message(self, _format: str, *args: object) -> None:
        pass


class FlightPlotServer(ThreadingHTTPServer):
    def __init__(self, samples: list[DriftTelemetry]) -> None:
        self.samples = samples
        self.start_requested = Event()
        self.flight_token = secrets.token_urlsafe(24)
        super().__init__(("127.0.0.1", 0), FlightPlotHandler)

    @property
    def url(self) -> str:
        return f"http://127.0.0.1:{self.server_port}/"


@contextmanager
def browser_plot(samples: list[DriftTelemetry], *, open_tab: bool = True) -> Iterator[FlightPlotServer]:
    with FlightPlotServer(samples) as server:
        server_thread = Thread(target=server.serve_forever, kwargs={"poll_interval": 0.1}, daemon=True)
        server_thread.start()
        try:
            if open_tab:
                Thread(target=webbrowser.open, args=(server.url,), daemon=True).start()
            yield server
        finally:
            server.shutdown()
            server_thread.join()
