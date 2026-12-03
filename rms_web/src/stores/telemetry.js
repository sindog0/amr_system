export const navLabels = {
  unknown: '暂无目标', accepted: '已接受', executing: '执行中', canceling: '取消中',
  succeeded: '已到达', canceled: '已取消', aborted: '失败',
};
export const batteryLabels = {
  unknown: '状态未知', charging: '充电中', discharging: '放电中',
  not_charging: '未充电', full: '已充满',
};


const emptySnapshot = () => ({ brokerConnected: false, robots: [] });

export function createTelemetryStore(initialRobot) {
  let snapshot = emptySnapshot();
  let connected = false;
  let preferredRobot = initialRobot;
  const previousStatus = new Map();
  const events = [];

  function record(text) {
    events.unshift({ text, time: new Date() });
    if (events.length > 12) events.pop();
  }

  return {
    setConnection(value) {
      connected = value;
      if (!connected) snapshot = emptySnapshot();
    },
    setSnapshot(next) {
      for (const { id, online, state } of next.robots) {
        const previous = previousStatus.get(id) ?? {};
        const navigation = state?.navigation;
        if (typeof online === 'boolean' && online !== previous.online) {
          record(`${id} ${online ? '上线' : '离线'}`);
        }
        if (navigation && navigation !== 'unknown' && navigation !== previous.navigation) {
          record(`${id} · 导航${navLabels[navigation]}`);
        }
        previousStatus.set(id, {
          online: online ?? previous.online,
          navigation: navigation ?? previous.navigation,
        });
      }
      snapshot = next;
    },
    selectRobot(id) {
      preferredRobot = id;
    },
    read() {
      const robot = snapshot.robots.find(({ id }) => id === preferredRobot) ?? snapshot.robots[0];
      return { ...snapshot, connected, robot, events };
    },
  };
}
