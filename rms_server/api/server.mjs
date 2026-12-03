import { spawn } from 'node:child_process';
import { readFileSync, readdirSync } from 'node:fs';
import { createServer } from 'node:http';
import { WebSocket, WebSocketServer } from 'ws';
import YAML from 'yaml';
import { connectTelemetry } from '../communication/telemetry.mjs';
import { createOrders } from '../device/orders.mjs';
import { loadBusinessMap } from '../map/business-map.mjs';

const host = process.env.RMS_HOST ?? '127.0.0.1';
const port = Number(process.env.RMS_PORT ?? 8080);
const videoId = process.env.RMS_VIDEO_ROBOT_ID ?? 'factory-amr-01';
const videoUrl = process.env.RMS_RTSP_URL ?? 'rtsp://127.0.0.1:8555/camera';
if (!['rtsp:', 'rtsps:'].includes(new URL(videoUrl).protocol)) {
  throw new Error('RMS_RTSP_URL must be an RTSP URL');
}

const mapFile = new URL(
  '../../robot_client/ros2_ws/src/simulation/factory_simulation/maps/factory_map.yaml',
  import.meta.url,
);
const { image, origin, resolution, factory_fixtures } = YAML.parse(readFileSync(mapFile, 'utf8'));
const pgm = readFileSync(new URL(image, mapFile));
const staticFiles = new Map([
  ['/', ['text/html; charset=utf-8', 'index.html']],
  ['/styles.css', ['text/css; charset=utf-8', 'src/styles.css']],
].map(([path, [type, file]]) => [
  path, [type, readFileSync(new URL(`../../rms_web/${file}`, import.meta.url))],
]));
// Register frontend modules at startup so HTTP requests can only read known assets.
function registerModules(directory, route) {
  for (const entry of readdirSync(directory, { withFileTypes: true })) {
    const path = `${route}/${entry.name}`;
    if (entry.isDirectory()) {
      registerModules(new URL(`${entry.name}/`, directory), path);
    } else if (entry.isFile() && entry.name.endsWith('.js')) {
      staticFiles.set(path, ['text/javascript; charset=utf-8',
        readFileSync(new URL(entry.name, directory))]);
    }
  }
}
registerModules(new URL('../../rms_web/src/', import.meta.url), '/src');
staticFiles.set('/map.pgm', ['application/octet-stream', pgm]);
const layout = loadBusinessMap(factory_fixtures);
staticFiles.set('/api/map/business', ['application/json', JSON.stringify(layout)]);
staticFiles.set('/api/config', ['application/json', JSON.stringify({ origin, resolution, videoId })]);

const players = new Set();
const server = createServer((request, response) => {
  const path = new URL(request.url, 'http://localhost').pathname;
  if (path === '/api/orders' && request.method === 'POST') {
    submitOrder(request, response);
  } else if (request.method === 'GET' && /^\/api\/orders\/[A-Za-z0-9_-]+$/.test(path)) {
    const order = orders.get(path.split('/').at(-1));
    sendJson(response, order ? 200 : 404, order ?? { error: 'Order not found' });
  } else if (request.method !== 'GET') {
    response.writeHead(405, { Allow: 'GET' }).end();
  } else if (path === '/video.mjpg') {
    streamVideo(response);
  } else if (staticFiles.has(path)) {
    const [type, data] = staticFiles.get(path);
    response.writeHead(200, { 'Content-Type': type, 'Cache-Control': 'no-store' }).end(data);
  } else {
    response.writeHead(404).end();
  }
});

function sendJson(response, status, data) {
  response.writeHead(status, { 'Content-Type': 'application/json', 'Cache-Control': 'no-store' })
    .end(JSON.stringify(data));
}

async function submitOrder(request, response) {
  if (!['127.0.0.1', '::1', '::ffff:127.0.0.1'].includes(request.socket.remoteAddress)) {
    sendJson(response, 403, { error: 'Dispatch is available from the RMS host only' });
    return;
  }
  if (request.headers['content-type']?.split(';')[0] !== 'application/json') {
    sendJson(response, 415, { error: 'Use application/json' });
    return;
  }
  let bytes = 0;
  const payload = [];
  try {
    for await (const part of request) {
      bytes += part.length;
      if (bytes > 4096) {
        sendJson(response, 413, { error: 'Order request too large' });
        return;
      }
      payload.push(part);
    }
    const [status, result] = await orders.dispatch(JSON.parse(Buffer.concat(payload)));
    sendJson(response, status, result);
  } catch (error) {
    sendJson(response, error instanceof SyntaxError ? 400 : 500, { error: 'Unable to submit order' });
  }
}

function streamVideo(response) {
  const worker = spawn('ffmpeg', [
    '-nostdin', '-loglevel', 'error', '-rtsp_transport', 'tcp', '-timeout', '5000000',
    '-i', videoUrl, '-an', '-vf', 'fps=8', '-c:v', 'mjpeg', '-q:v', '5',
    '-f', 'mpjpeg', '-boundary_tag', 'frame', 'pipe:1',
  ], { stdio: ['ignore', 'pipe', 'pipe'] });
  players.add(worker);
  const deadline = setTimeout(() => worker.kill(), 8000);
  worker.stderr.resume();
  worker.stdout.once('data', (chunk) => {
    clearTimeout(deadline);
    if (response.destroyed) return;
    response.writeHead(200, {
      'Content-Type': 'multipart/x-mixed-replace; boundary=frame',
      'Cache-Control': 'no-store',
    });
    response.write(chunk);
    worker.stdout.pipe(response);
  });
  const finish = () => {
    clearTimeout(deadline);
    players.delete(worker);
    if (response.destroyed || response.writableEnded) return;
    if (response.headersSent) {
      response.end();
    } else {
      response.writeHead(503, { 'Content-Type': 'text/plain' }).end('Camera stream unavailable');
    }
  };
  worker.once('error', finish);
  worker.once('close', finish);
  response.once('close', () => {
    clearTimeout(deadline);
    worker.kill();
  });
}

const sockets = new WebSocketServer({ server, path: '/ws', maxPayload: 4096 });
const telemetry = connectTelemetry(
  process.env.RMS_MQTT_URL ?? 'mqtt://127.0.0.1:18883', broadcast,
  (event) => orders.receive(event),
);
const orders = createOrders(layout, telemetry, broadcast);
function snapshot() {
  const data = telemetry.snapshot();
  return { ...data, robots: data.robots.map((robot) => ({ ...robot, order: orders.latest(robot.id) })) };
}
function broadcast() {
  if (!sockets.clients.size) return;
  const payload = JSON.stringify(snapshot());
  for (const client of sockets.clients) {
    if (client.readyState === WebSocket.OPEN && client.bufferedAmount < 64_000) {
      client.send(payload);
    }
  }
}
sockets.on('connection', (socket) => socket.send(JSON.stringify(snapshot())));
const heartbeat = setInterval(() => { orders.expire(); broadcast(); }, 1000);

server.listen(port, host, () => console.log(`RMS http://${host}:${server.address().port}`));
for (const signal of ['SIGINT', 'SIGTERM']) {
  process.once(signal, () => {
    clearInterval(heartbeat);
    telemetry.close();
    for (const player of players) player.kill();
    for (const socket of sockets.clients) socket.terminate();
    sockets.close();
    server.close();
  });
}
