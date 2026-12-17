import { connectTelemetry, loadConfig, loadMap } from '../api/rms.js';
import { createOrderPanel } from '../components/order-panel.js';
import { createCameraPanel } from '../components/camera-panel.js';
import { renderRobotDetails, displayTime } from '../components/robot-details.js';
import { createRobotList } from '../components/robot-list.js';
import { createTrackingMap } from '../components/tracking-map.js';
import { selectedRobotFromUrl, updateSelectedRobotUrl } from '../router/robot-selection.js';
import { createTelemetryStore } from '../stores/telemetry.js';

const el = (id) => document.getElementById(id);

export function mountDashboard() {
  const store = createTelemetryStore(selectedRobotFromUrl());
  const renderList = createRobotList(el('robots'), el('empty'), (id) => {
    store.selectRobot(id);
    updateSelectedRobotUrl(id);
    render();
  });
  const map = createTrackingMap(el('map'));
  const renderCamera = createCameraPanel();
  const renderOrders = createOrderPanel(stations => { map.setWorkstations(stations); render(); });
  let config;
  let lastEvent;

  function render() {
    const { connected, brokerConnected, robots, robot, events } = store.read();
    const status = el('connection');
    status.textContent = !connected ? '监控服务已断开，正在重连'
      : brokerConnected ? 'MQTT 已连接' : '等待 MQTT Broker';
    status.classList.toggle('online', connected && brokerConnected);
    el('online-count').textContent = `${robots.filter(({ online }) => online === true).length} / ${robots.length}`;
    if (events[0] !== lastEvent) {
      el('events').replaceChildren(...events.map(({ text, time }) => {
        const item = document.createElement('li');
        const stamp = document.createElement('time');
        stamp.textContent = displayTime(time);
        item.append(stamp, text);
        return item;
      }));
      lastEvent = events[0];
    }
    renderList(robots, robot?.id);
    const pose = renderRobotDetails(robot);
    map.draw(pose);
    renderCamera(robot, config?.videoId);
    renderOrders(robot);
  }

  const updateClock = () => { el('clock').textContent = displayTime(new Date()); };
  updateClock();
  setInterval(updateClock, 1000);
  connectTelemetry({
    onConnection(connected) { store.setConnection(connected); render(); },
    onSnapshot(snapshot) { store.setSnapshot(snapshot); render(); },
  });
  loadConfig().then((value) => {
    config = value;
    render();
    return loadMap();
  }).then((buffer) => {
    map.load(buffer, config);
    render();
  }).catch((error) => {
    console.error(error);
    map.showError();
  });
}
