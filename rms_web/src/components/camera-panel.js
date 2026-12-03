import { videoSource } from '../api/rms.js';

const el = (id) => document.getElementById(id);

export function createCameraPanel() {
  let videoOn = false;
  let cameraRobot = null;
  let hasCamera = false;
  function closeVideo() {
    videoOn = false;
    delete el('video-status').dataset.error;
    el('video').removeAttribute('src');
    el('video').hidden = true;
    el('video-status').hidden = false;
    el('video-toggle').textContent = '打开画面';
  }

  el('video-toggle').addEventListener('click', () => {
    delete el('video-status').dataset.error;
    if (videoOn) {
      closeVideo();
      syncAvailability();
      return;
    }
    videoOn = true;
    el('video-status').textContent = '正在连接摄像头';
    el('video-toggle').textContent = '关闭画面';
    el('video').src = videoSource();
  });
  el('video').addEventListener('load', () => {
    if (!videoOn) return;
    el('video').hidden = false;
    el('video-status').hidden = true;
  });
  el('video').addEventListener('error', () => {
    if (!videoOn) return;
    closeVideo();
    el('video-status').dataset.error = 'true';
    el('video-status').textContent = '摄像头未响应，可重新打开画面';
  });


  function syncAvailability() {
    if (!videoOn && !el('video-status').dataset.error) {
      el('video-status').textContent = hasCamera
        ? '点击打开实时画面' : '等待已配置摄像头的机器人上线';
    }
  }

  return (robot, videoId) => {
    const next = robot?.id === videoId ? robot?.id : null;
    if (cameraRobot !== next || (videoOn && robot?.online !== true)) closeVideo();
    cameraRobot = next;
    hasCamera = Boolean(next && robot?.online === true);
    el('camera-source').textContent = next ? `${next} · 车载相机` : '车载相机';
    el('video-toggle').disabled = !hasCamera;
    syncAvailability();
  };
}
