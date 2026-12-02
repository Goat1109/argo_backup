'use strict';

{
  const canvas = $('epicMapCanvas');
  const note = $('epicMapNote');
  const palette = getComputedStyle(document.documentElement);
  const colors = {
    background: palette.getPropertyValue('--paper').trim(),
    boundary: palette.getPropertyValue('--muted').trim(),
    trail: palette.getPropertyValue('--accent').trim(),
    text: palette.getPropertyValue('--ink').trim(),
    points: palette.getPropertyValue('--map-points').trim(),
  };
  const pointLayer = document.createElement('canvas');
  let map = null;
  let image = null;
  let imageKey = null;
  let busy = false;
  const statusText = {
    idle: '지도 대기',
    waiting: '위치 수신 대기',
    live: '누적 중',
    stopped: '마지막 지도',
    error: '지도 오류'
  };

  function draw() {
    const width = canvas.clientWidth;
    const height = canvas.clientHeight;
    if (!width || !height) return;
    const pixelRatio = Math.min(window.devicePixelRatio || 1, 2);
    canvas.width = Math.round(width * pixelRatio);
    canvas.height = Math.round(height * pixelRatio);
    const ctx = canvas.getContext('2d');
    ctx.scale(pixelRatio, pixelRatio);
    if (!map?.origin) return;

    const margin = 18;
    const spanX = map.width * map.cell;
    const spanY = map.height * map.cell;
    const scale = Math.min((width - 2 * margin) / spanX, (height - 2 * margin) / spanY);
    if (scale <= 0) return;
    const left = (width - spanX * scale) / 2;
    const top = (height - spanY * scale) / 2;
    const px = x => left + (x - map.origin[0]) * scale;
    const py = y => top + (map.origin[1] + spanY - y) * scale;
    ctx.fillStyle = colors.background;
    for (const [x0,y0,x1,y1] of map.bounds) {
      ctx.fillRect(px(x0), py(y1), (x1 - x0) * scale, (y1 - y0) * scale);
    }
    if (image) {
      ctx.imageSmoothingEnabled = false;
      ctx.drawImage(image, left, top, spanX * scale, spanY * scale);
    }
    ctx.strokeStyle = colors.boundary;
    ctx.setLineDash([4,3]);
    for (const [x0,y0,x1,y1] of map.bounds) {
      ctx.strokeRect(px(x0), py(y1), (x1 - x0) * scale, (y1 - y0) * scale);
    }
    ctx.setLineDash([]);
    ctx.strokeStyle = colors.trail;
    ctx.fillStyle = colors.trail;
    ctx.lineWidth = 2.3;
    ctx.lineJoin = 'round';
    ctx.lineCap = 'round';
    ctx.beginPath();
    for (const [index,[x,y]] of map.path.entries()) {
      if (index === 0) ctx.moveTo(px(x), py(y));
      else ctx.lineTo(px(x), py(y));
    }
    if (map.pose && map.path.length) ctx.lineTo(px(map.pose[0]), py(map.pose[1]));
    ctx.stroke();
    if (map.pose) {
      ctx.beginPath();
      ctx.arc(px(map.pose[0]), py(map.pose[1]), 3.5, 0, 2 * Math.PI);
      ctx.fill();
    }
    ctx.fillStyle = colors.text;
    ctx.font = '11px sans-serif';
    ctx.fillText('+Y ↑', 8, 14);
    ctx.fillText('+X →', width - 36, height - 6);
  }

  function colorPoints(bitmap) {
    pointLayer.width = bitmap.naturalWidth;
    pointLayer.height = bitmap.naturalHeight;
    const ctx = pointLayer.getContext('2d');
    ctx.drawImage(bitmap, 0, 0);
    ctx.globalCompositeOperation = 'source-in';
    ctx.fillStyle = colors.points;
    ctx.fillRect(0, 0, pointLayer.width, pointLayer.height);
    return pointLayer;
  }

  async function refresh() {
    if (busy || state.tab !== 'operate' || document.hidden || !state.csrf) return;
    busy = true;
    try {
      const next = await api('/api/epic-map');
      if (next.image !== imageKey) {
        imageKey = next.image;
        image = null;
        if (next.image) {
          const bitmap = new Image();
          bitmap.src = 'data:image/png;base64,' + next.image;
          try {
            await bitmap.decode();
            image = colorPoints(bitmap);
          } catch (_) {
            imageKey = null;
          }
        }
      }
      const hasMapToDraw = map?.origin || next.origin;
      map = next;
      note.textContent = statusText[next.status] || '';
      if (hasMapToDraw) draw();
    } catch (_) {
      note.textContent = '지도 수신 끊김';
    } finally {
      busy = false;
    }
  }

  const resize = new ResizeObserver(draw);
  resize.observe(canvas);
  setInterval(refresh, 1000);
  document.addEventListener('visibilitychange', refresh);
  refresh();
}
