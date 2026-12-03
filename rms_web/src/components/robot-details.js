import { batteryLabels, navLabels } from '../stores/telemetry.js';

const el = (id) => document.getElementById(id);
export const displayTime = (date) => date.toLocaleTimeString('zh-CN', { hour12: false });

export function renderRobotDetails(robot) {
  const { battery, pose, navigation, timestamp } = robot?.state ?? {};
  el('robot-id').textContent = robot?.id ?? '—';
  el('online').textContent = robot?.online === true ? '在线' : robot?.online === false ? '离线' : '未知';
  el('online').classList.toggle('online', robot?.online === true);
  el('battery').textContent = typeof battery?.percentage === 'number'
    ? `${Math.round(battery.percentage * 100)}%` : '—';
  el('battery-ring').style.setProperty(
    '--level', typeof battery?.percentage === 'number' ? `${battery.percentage * 100}%` : '0%',
  );
  el('battery-status').textContent = battery ? batteryLabels[battery.status] : '';
  el('navigation').textContent = navLabels[navigation] ?? '—';
  el('pose').textContent = pose
    ? `X ${pose.x_m.toFixed(2)} m · Y ${pose.y_m.toFixed(2)} m · ${Math.round(pose.yaw_rad * 180 / Math.PI)}°`
    : '等待位姿';
  el('updated').textContent = timestamp ? displayTime(new Date(timestamp)) : '—';
  el('coordinates').textContent = pose ? `${pose.x_m.toFixed(2)} / ${pose.y_m.toFixed(2)} m` : '—';
  el('heading').textContent = pose ? `${Math.round(pose.yaw_rad * 180 / Math.PI)}°` : '—';
  el('voltage').textContent = typeof battery?.voltage_v === 'number' ? `${battery.voltage_v.toFixed(1)} V` : '—';
  el('current').textContent = typeof battery?.current_a === 'number' ? `${battery.current_a.toFixed(1)} A` : '—';
  return pose;
}
