export function selectedRobotFromUrl() {
  return new URL(location.href).searchParams.get('robot');
}

export function updateSelectedRobotUrl(id) {
  const url = new URL(location.href);
  url.searchParams.set('robot', id);
  history.replaceState(history.state, '', url);
}
