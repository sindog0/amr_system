import { loadBusinessMap, sendNavigation } from '../api/rms.js';

const statuses = {
  submitted: '已提交，等待车端确认', accepted: '车端已接单', executing: '导航执行中',
  succeeded: '已到达', interrupted: '任务已中断', failed: '导航失败', rejected: '车端拒绝', canceled: '已取消',
};
const reasons = {
  expired: '指令已过期', busy: '已有正在执行的指令', orders_disabled: '探索模式拒绝后台指令',
  task_executor_unavailable: '车端任务执行器暂未就绪',
  navigation_unavailable: 'Nav2 暂未就绪', nav2_rejected: 'Nav2 拒绝目标',
  nav2_failed: 'Nav2 未能到达目标', no_robot_ack: '车端未确认',
  task_no_longer_active: '车端已无此任务，最终结果未收到',
  mqtt_publish_failed: 'MQTT 发布失败',
};
const busy = new Set(['submitted', 'accepted', 'executing']);

export function createOrderPanel() {
  const form = document.getElementById('order-form');
  const target = document.getElementById('order-target');
  const submit = document.getElementById('order-submit');
  const status = document.getElementById('order-status');
  const heartbeat = document.getElementById('order-heartbeat');
  let robot;
  let notification = '';
  let pending = false;

  function render() {
    submit.disabled = !robot?.online || !target.value || pending || busy.has(robot?.order?.status);
    heartbeat.textContent = robot?.heartbeat === 'fresh' ? '心跳正常'
      : robot?.heartbeat === 'stale' ? '心跳超时或离线' : '等待心跳';
    const order = robot?.order;
    const label = order?.status_confirmed === false ? '等待车端确认任务状态' : statuses[order?.status];
    status.textContent = notification || (order
      ? `${order.slot_id ?? order.station_id} · ${label}${order.reason ? ` · ${reasons[order.reason] ?? order.reason}` : ''}`
      : '暂无指令');
  }

  loadBusinessMap().then((layout) => {
    for (const [label, kind, entries] of [
      ['停靠站点', 'station_id', layout.stations], ['货位', 'slot_id', layout.slots],
    ]) {
      const group = document.createElement('optgroup');
      group.label = label;
      for (const { id } of entries) group.append(new Option(id, `${kind}:${id}`));
      target.append(group);
    }
  }).catch(() => { notification = '业务地图不可用'; render(); });

  target.addEventListener('change', () => { notification = ''; render(); });
  form.addEventListener('submit', async (event) => {
    event.preventDefault();
    if (submit.disabled) return;
    const selected = robot.id;
    pending = true;
    notification = '';
    render();
    try {
      const order = await sendNavigation(selected, target.value);
      if (robot?.id === selected && robot.order?.order_id !== order.order_id) {
        robot = { ...robot, order };
      }
    } catch (error) {
      if (robot?.id === selected) notification = error.message;
    } finally {
      pending = false;
      render();
    }
  });

  return (next) => {
    if (next?.id !== robot?.id) notification = '';
    robot = next;
    render();
  };
}
