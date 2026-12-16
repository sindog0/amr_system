async function fetchResource(path) {
  const response = await fetch(path);
  if (!response.ok) throw new Error(`RMS returned ${response.status} for ${path}`);
  return response;
}

export const loadConfig = async () => (await fetchResource('/api/config')).json();
export const loadMap = async () => (await fetchResource('/map.pgm')).arrayBuffer();
export const videoSource = () => `/video.mjpg?${Date.now()}`;

export function connectTelemetry({ onConnection, onSnapshot }) {
  const url = new URL('/ws', location.href);
  url.protocol = location.protocol === 'https:' ? 'wss:' : 'ws:';
  function connect() {
    const socket = new WebSocket(url);
    socket.addEventListener('open', () => onConnection(true));
    socket.addEventListener('message', ({ data }) => onSnapshot(JSON.parse(data)));
    socket.addEventListener('close', () => {
      onConnection(false);
      setTimeout(connect, 1500);
    });
  }
  connect();
}

export const loadBusinessMap = async () => (await fetchResource('/api/map/business')).json();

export async function sendNavigation(robotId, target, type = 'navigate') {
  const [kind, id] = target.split(':');
  const response = await fetch('/api/orders', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ robot_id: robotId, type, [kind]: id }),
  });
  const result = await response.json();
  if (!response.ok) throw new Error(result.error ?? '指令发送失败');
  return result;
}

export async function cancelNavigation(orderId) {
  const response = await fetch(`/api/orders/${encodeURIComponent(orderId)}/cancel`, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
  });
  const result = await response.json();
  if (!response.ok) throw new Error(result.error ?? '取消请求发送失败');
  return result;
}
