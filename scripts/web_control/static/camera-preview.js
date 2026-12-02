'use strict';

async function readCameraFrames(path, signal, onFrame) {
  const response = await fetch(path + '?format=frames', {
    credentials: 'same-origin', signal,
  });
  if (!response.ok || !response.body) return response.status;

  const reader = response.body.getReader();
  const header = new Uint8Array(4);
  const size = new DataView(header.buffer);
  let buffer = header;
  let written = 0;
  try {
    while (!signal.aborted) {
      const {value, done} = await reader.read();
      if (done || signal.aborted) return;
      let cursor = 0;
      while (cursor < value.length) {
        const count = Math.min(buffer.length - written, value.length - cursor);
        buffer.set(value.subarray(cursor, cursor + count), written);
        cursor += count;
        written += count;
        if (written < buffer.length) continue;
        written = 0;
        if (buffer === header) {
          const length = size.getUint32(0);
          if (length < 4 || length > 8 * 1024 * 1024) return;
          buffer = new Uint8Array(length);
        } else {
          onFrame(buffer);
          buffer = header;
        }
      }
    }
  } finally {
    reader.releaseLock();
  }
}


{
  const panel = $('cameraPreviewPanel');
  const waiting = '영상 대기';
  const reconnecting = '재연결 중';
  const cameras = [
    ['cameraPreviewImage', 'cameraPreviewNote', '/api/camera/live'],
    ['rearCameraPreviewImage', 'rearCameraPreviewNote', '/api/camera/live/rear'],
  ].map(([image, note, path]) => ({
    image: $(image), note: $(note), path, connection: null,
    lastFrameAt: 0, retryAt: 0, url: null, decoding: false,
  }));

  function setNote(camera, message) {
    if (camera.note.textContent !== message) camera.note.textContent = message;
  }

  function stop(camera, clear = false) {
    camera.connection?.abort();
    camera.connection = null;
    camera.retryAt = performance.now() + (clear ? 0 : 800);
    if (clear) {
      camera.image.hidden = true;
      if (camera.url) {
        camera.image.removeAttribute('src');
        URL.revokeObjectURL(camera.url);
        camera.url = null;
      }
      camera.decoding = false;
    }
    setNote(camera, camera.image.hidden ? waiting : reconnecting);
  }

  function display(camera, frame) {
    camera.lastFrameAt = performance.now();
    if (camera.decoding) return;
    const previous = camera.url;
    camera.url = URL.createObjectURL(new Blob([frame], {type: 'image/jpeg'}));
    camera.decoding = true;
    camera.image.src = camera.url;
    if (previous) URL.revokeObjectURL(previous);
  }

  function start(camera, now) {
    const connection = new AbortController();
    camera.connection = connection;
    camera.lastFrameAt = now;
    readCameraFrames(camera.path, connection.signal, frame => display(camera, frame)).catch(() => {}).finally(() => {
      if (camera.connection === connection) stop(camera);
    });
  }

  function syncPreview() {
    const visible = panel.open && state.tab === 'operate' && !document.hidden && state.csrf;
    const now = performance.now();
    for (const camera of cameras) {
      if (!visible) {
        if (camera.connection || camera.url) stop(camera, true);
        continue;
      }
      if (camera.connection && now - camera.lastFrameAt > 3500) stop(camera);
      if (!camera.connection && now >= camera.retryAt) start(camera, now);
    }
  }

  for (const camera of cameras) {
    camera.image.addEventListener('load', () => {
      if (!camera.url) return;
      camera.decoding = false;
      camera.image.hidden = false;
      setNote(camera, camera.connection ? '영상 수신 중' : reconnecting);
    });
    camera.image.addEventListener('error', () => {
      camera.decoding = false;
      if (camera.url) setNote(camera, '영상 복구 중');
    });
  }
  panel.addEventListener('toggle', syncPreview);
  document.addEventListener('argo:tab', syncPreview);
  document.addEventListener('visibilitychange', syncPreview);
  setInterval(syncPreview, 500);
}
