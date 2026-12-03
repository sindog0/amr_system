export function createRobotList(list, empty, onSelect) {
  const robotButtons = new Map();
  return (robots, selected) => {
    const ids = new Set(robots.map(({ id }) => id));
    for (const [id, button] of robotButtons) {
      if (!ids.has(id)) {
        button.remove();
        robotButtons.delete(id);
      }
    }
    for (const { id, online, state } of robots) {
      if (!robotButtons.has(id)) {
        const button = document.createElement('button');
        button.className = 'robot';
        const line = document.createElement('span');
        line.className = 'robot-line';
        const name = document.createElement('strong');
        name.textContent = id;
        line.append(name, document.createElement('small'));
        const level = document.createElement('span');
        level.className = 'robot-level';
        const track = document.createElement('span');
        track.className = 'robot-track';
        track.append(document.createElement('i'));
        level.append(track, document.createElement('small'));
        button.append(line, level);
        button.addEventListener('click', () => {
          onSelect(id);
        });
        list.append(button);
        robotButtons.set(id, button);
      }
      const button = robotButtons.get(id);
      const percent = state?.battery?.percentage;
      const status = button.querySelector('.robot-line small');
      status.textContent = online === true ? '在线' : online === false ? '离线' : '未知';
      status.classList.toggle('online', online === true);
      button.querySelector('.robot-track i').style.width =
        typeof percent === 'number' ? `${percent * 100}%` : '0%';
      button.querySelector('.robot-level small').textContent =
        typeof percent === 'number' ? `${Math.round(percent * 100)}%` : '—';
      button.setAttribute('aria-pressed', String(id === selected));
    }
    empty.hidden = ids.size > 0;
  };
}
