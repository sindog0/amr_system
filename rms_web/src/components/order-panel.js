import { loadBusinessMap, sendNavigation, cancelNavigation } from '../api/rms.js';

const statuses = {
  submitted: '已提交，等待车端确认', canceling: '正在取消', accepted: '车端已接单', executing: '导航执行中',
  succeeded: '已到达', interrupted: '任务已中断', failed: '导航失败', rejected: '车端拒绝', canceled: '已取消',
};
const reasons = {
  PICK_SERVER_UNAVAILABLE: "抓取服务未启动", GRIPPER_ALREADY_HOLDING: "夹爪仍在持物",
  DOCKING: '视觉对接中', PICKING: '机械臂抓取中',
  VISION_PICK_GRIP_CONFIRMED: '夹爪反馈正常，未二次视觉复核',
  expired: '指令已过期', busy: '已有正在执行的指令', orders_disabled: '探索模式拒绝后台指令',
  task_executor_unavailable: '车端任务执行器暂未就绪',
  navigation_unavailable: 'Nav2 暂未就绪', nav2_rejected: 'Nav2 拒绝目标',
  nav2_failed: 'Nav2 未能到达目标', no_robot_ack: '车端未确认',
  task_no_longer_active: '车端已无此任务，最终结果未收到',
  mqtt_publish_failed: 'MQTT 发布失败',
};
const steps = {
  NAVIGATE: '导航', NAVIGATE_TO_RACK: '前往货架', DOCK_TO_RACK: '货架对接',
  DETECT_OBJECT: '识别货物', PLAN_GRASP: '规划抓取', OPEN_GRIPPER: '打开夹爪',
  PRE_GRASP: '到达预抓位', APPROACH: '接近货物', GRASP: '闭爪',
  LIFT: '抬升', RETREAT: '回撤', VERIFY_GRASP: '验证夹持',
};
const busy = new Set(['submitted', 'accepted', 'executing', 'canceling']);

export function createOrderPanel(onWorkstations = () => {}) {
  const form = document.getElementById('order-form');
  const target = document.getElementById('order-target');
  const submit = document.getElementById('order-submit');
  const pick = document.getElementById('order-pick');
  const cancel = document.getElementById('order-cancel');
  const status = document.getElementById('order-status');
  const heartbeat = document.getElementById('order-heartbeat');
  const pickTargets = new Set();
  let robot;
  let notification = '';
  let pending = false;

  function render() {
    submit.disabled = !robot?.online || !target.value || pending || busy.has(robot?.order?.status);
    heartbeat.textContent = robot?.heartbeat === 'fresh' ? '心跳正常'
      : robot?.heartbeat === 'stale' ? '心跳超时或离线' : '等待心跳';
    const order = robot?.order;
    pick.hidden = !pickTargets.has(target.value);
    pick.disabled = pick.hidden || submit.disabled;
    cancel.disabled = pending || !robot?.online || order?.cancel_pending ||
      !['accepted', 'executing'].includes(order?.status);
    const pickLabels = { executing: '取货执行中', succeeded: '抓取流程完成', failed: '取货失败' };
    const labels = order?.type === 'navigate_and_pick' ? { ...statuses, ...pickLabels } : statuses;
    const label = order?.status_confirmed === false ? '等待车端确认任务状态' : labels[order?.status];
    const step = steps[order?.step] ?? order?.step;
    const fault = order?.error_code ? `L${order.severity} ${order.error_code}` : '';
    const reason = reasons[order?.reason] ?? order?.reason;
    status.textContent = notification || (order
      ? [order.slot_id ?? order.station_id, label, step, fault, reason].filter(Boolean).join(' · ')
      : '暂无指令');
  }

  loadBusinessMap().then((layout) => {
    const workstations = layout.stations.filter(s => s.type === 'workstation');
    onWorkstations(workstations);
    for (const [label, kind, entries] of [
      ['搬运工位', 'station_id', workstations],
      ['停靠站点', 'station_id', layout.stations.filter(s => s.type !== 'workstation')],
      ['货位', 'slot_id', layout.slots],
    ]) {
      const group = document.createElement('optgroup');
      group.label = label;
      for (const { id, name, pick_station_id } of entries) {
        const value = `${kind}:${id}`;
        if (pick_station_id) pickTargets.add(value);
        const label = kind === 'slot_id' && !pick_station_id ? `${id}（仅导航）` : id;
        group.append(new Option(name ? `${label} · ${name}` : label, value));
      }
      target.append(group);
    }
  }).catch(() => { notification = '业务地图不可用'; render(); });

  cancel.addEventListener('click', async () => {
    if (cancel.disabled) return;
    const id = robot.order.order_id;
    pending = true;
    render();
    try {
      await cancelNavigation(id);
    } catch (error) {
      if (robot?.order?.order_id === id) notification = error.message;
    } finally {
      pending = false;
      render();
    }
  });
  target.addEventListener('change', () => { notification = ''; render(); });
  form.addEventListener('submit', async (event) => {
    event.preventDefault();
    if (submit.disabled) return;
    const selected = robot.id;
    pending = true;
    notification = '';
    render();
    try {
      const order = await sendNavigation(selected, target.value,
        event.submitter === pick ? 'navigate_and_pick' : 'navigate');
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
