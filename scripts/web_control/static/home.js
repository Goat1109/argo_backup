'use strict';

{
  const panel = $('tab-home');
  const preview = $('homeVideo');
  const spare = preview.cloneNode();
  spare.removeAttribute('id');
  preview.after(spare);
  const frames = [preview, spare].map(image => ({image, url: null}));
  const canvas = $('homeMap');
  const palette = getComputedStyle(document.documentElement);
  const mapColors = {
    grid: palette.getPropertyValue('--line').trim(),
    text: palette.getPropertyValue('--muted').trim(),
    ink: palette.getPropertyValue('--ink').trim(),
    accent: palette.getPropertyValue('--accent').trim(),
  };
  const buttons = [...panel.querySelectorAll('[data-home-camera]')];
  const cameras = {
    rear: {label: '후방', path: '/api/camera/live/rear'},
    front: {label: '전방', path: '/api/camera/live'},
  };
  const trail = [];
  const video = {selected: 'rear', request: null, displayed: null, pending: null,
    retryAt: 0, received: [], lastFrame: -Infinity, lastImage: -Infinity, busy: false};
  let navigation = null;
  let frameKey = null;
  let lastSnapshot;

  const isVisible = () => state.csrf && !$('app').hidden && !panel.hidden && !document.hidden;
  const vector = value => Array.isArray(value) && value.length === 3 && value.every(finite);
  const measure = (value, unit, digits = 1) => finite(value) ? value.toFixed(digits) + unit : '—';
  const set = (id, value) => { if ($(id).textContent !== value) $(id).textContent = value; };

  function timeLeft(battery, armed) {
    if (finite(battery.time_remaining_s) && battery.time_remaining_s > 0)
      return [duration(battery.time_remaining_s), 'FC 배터리 잔여시간 추정'];
    if (armed && finite(battery.estimated_remaining_s))
      return ['약 ' + duration(battery.estimated_remaining_s), '최근 비행 중 배터리 소모율 기준'];
    return ['—', '잔여시간 추정 대기'];
  }

  function duration(seconds) {
    const total = Math.floor(seconds);
    return Math.floor(total / 60) + ':' + String(total % 60).padStart(2, '0');
  }

  function render(snapshot) {
    const telemetry = snapshot?.telemetry;
    const data = telemetry?.fresh ? telemetry.data || {} : {};
    const known = data.checks?.heartbeat === true;
    const flight = known ? data.telemetry || {} : {};
    const battery = flight.battery_fresh ? flight.battery || {} : {};
    const od = data.telemetry?.odometry || {};
    const nav = flight.navigation || {};
    const [status, tone] = snapshot ? flightStatus(data, telemetry?.epic?.fresh ? telemetry.epic.data || {} : {}, known)
      : ['웹 연결 끊김', 'bad'];
    set('homeMode', compactMode(data, known));
    set('homeStatus', status);
    $('homeStatus').dataset.tone = tone;

    set('homeBattery', measure(battery.remaining_pct, '%', 0));
    const batteryBar = $('homeBatteryBar');
    batteryBar.hidden = !finite(battery.remaining_pct);
    if (finite(battery.remaining_pct)) batteryBar.value = battery.remaining_pct;
    batteryBar.dataset.low = finite(battery.remaining_pct) && battery.remaining_pct <= 20;
    const [remaining, source] = timeLeft(battery, data.armed);
    set('homeRemaining', remaining);
    $('homeRemaining').title = source;

    const {position_ned: point, home_ned: home, velocity_ned: velocity, heading_deg: heading} = nav;
    const relative = vector(point) && vector(home);
    set('homeHeight', measure(relative ? home[2] - point[2] : null, ' m'));
    set('homeDistance', measure(relative ? Math.hypot(point[0] - home[0], point[1] - home[1]) : null, ' m'));
    set('homeSpeed', measure(vector(velocity) ? Math.hypot(velocity[0], velocity[1]) : null, ' m/s'));
    const up = vector(velocity) ? -velocity[2] : null;
    const vertical = finite(up) && Math.abs(up) >= .05 ? (up > 0 ? '↑ ' : '↓ ') + measure(Math.abs(up), ' m/s') : measure(finite(up) ? 0 : null, ' m/s');
    set('homeVertical', vertical);
    set('homeHeading', finite(heading) ? Math.round(heading) % 360 + '°' : '방위 —');
    set('homeEv', measure(od.hz > 0 && od.age_median_ms >= 0 ? od.age_median_ms : null, ' ms', 0));
    set('homeCpu', measure(snapshot?.system?.cpu_percent, '%'));
    set('homeRam', measure(snapshot?.system?.memory_percent, '%'));

    if (vector(point)) {
      const key = JSON.stringify([nav.session, nav.frame, home]);
      if (frameKey !== key) trail.length = 0;
      frameKey = key;
      const last = trail.at(-1);
      if (!last || Math.hypot(last[0] - point[0], last[1] - point[1]) >= .15) {
        trail.push(point);
        if (trail.length > 420) trail.shift();
      }
    }
    navigation = vector(point) ? nav : null;
    drawMap();
  }

  function drawMap() {
    if (!isVisible()) return;
    const {clientWidth: width, clientHeight: height} = canvas;
    if (width < 1 || height < 1) return;
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    const pixelWidth = Math.round(width * dpr), pixelHeight = Math.round(height * dpr);
    if (canvas.width !== pixelWidth) canvas.width = pixelWidth;
    if (canvas.height !== pixelHeight) canvas.height = pixelHeight;
    const c = canvas.getContext('2d');
    if (!c) return;
    c.setTransform(dpr, 0, 0, dpr, 0, 0);
    c.clearRect(0, 0, width, height);
    $('homeMapWait').hidden = !!navigation;
    set('homeMapScale', '');
    if (!navigation) return;

    const {position_ned: point, home_ned: home, heading_deg: heading} = navigation;
    const points = [...trail, point];
    if (vector(home)) points.push(home);
    const north = points.map(p => p[0]), east = points.map(p => p[1]);
    const south = Math.min(...north), top = Math.max(...north);
    const west = Math.min(...east), right = Math.max(...east);
    const scale = Math.min(Math.max(1, width - 36) / Math.max(6, right - west),
      Math.max(1, height - 36) / Math.max(6, top - south));
    const toX = e => width / 2 + (e - (right + west) / 2) * scale;
    const toY = n => height / 2 - (n - (top + south) / 2) * scale;
    const magnitude = 10 ** Math.floor(Math.log10(Math.max(1, 24 / scale)));
    const grid = magnitude * [1, 2, 5, 10].find(factor => magnitude * factor * scale >= 24);
    const step = grid * scale;
    c.beginPath();
    for (let x = ((toX(0) % step) + step) % step; x < width; x += step) {
      c.moveTo(x, 0); c.lineTo(x, height);
    }
    for (let y = ((toY(0) % step) + step) % step; y < height; y += step) {
      c.moveTo(0, y); c.lineTo(width, y);
    }
    c.strokeStyle = mapColors.grid; c.lineWidth = 1; c.stroke();
    c.fillStyle = mapColors.text; c.font = '10px sans-serif';
    c.fillText('↑ X', 7, 14);
    set('homeMapScale', '격자 ' + grid + ' m');

    if (trail.length) {
      c.beginPath();
      c.moveTo(toX(trail[0][1]), toY(trail[0][0]));
      for (const p of trail) c.lineTo(toX(p[1]), toY(p[0]));
      c.lineTo(toX(point[1]), toY(point[0]));
      c.strokeStyle = mapColors.accent; c.lineWidth = 2; c.stroke();
    }
    if (vector(home)) {
      const x = toX(home[1]), y = toY(home[0]);
      c.beginPath(); c.arc(x, y, 6, 0, Math.PI * 2);
      c.strokeStyle = mapColors.ink; c.stroke();
    }
    c.save();
    c.translate(toX(point[1]), toY(point[0]));
    c.fillStyle = mapColors.accent;
    c.beginPath();
    if (finite(heading)) {
      c.rotate(heading * Math.PI / 180);
      c.moveTo(0, -9); c.lineTo(6, 7); c.lineTo(0, 4); c.lineTo(-6, 7); c.closePath();
    } else {
      c.arc(0, 0, 4, 0, Math.PI * 2);
    }
    c.fill();
    c.restore();
  }

  function clearFrame(slot) {
    if (!slot) return;
    slot.image.hidden = true;
    slot.image.removeAttribute('src');
    if (slot.url) URL.revokeObjectURL(slot.url);
    slot.url = null;
  }

  function stopVideo(clear = false) {
    video.request?.controller.abort();
    video.request = null;
    video.received.length = 0;
    video.lastFrame = -Infinity;
    if (clear) {
      clearFrame(video.pending);
      video.pending = null;
      clearFrame(video.displayed);
      video.displayed = null;
      video.lastImage = -Infinity;
    }
  }

  function showFrame(frame, request) {
    if (video.request !== request) return;
    const now = performance.now();
    video.lastFrame = now;
    video.received.push(now);
    if (video.received.length > 180) video.received.shift();
    if (video.pending) return;
    // Decode into the hidden image so the previous frame stays on screen.
    const slot = frames.find(candidate => candidate !== video.displayed);
    slot.url = URL.createObjectURL(new Blob([frame], {type: 'image/jpeg'}));
    slot.receivedAt = now;
    video.pending = slot;
    slot.image.src = slot.url;
  }

  function renderVideoStatus(now) {
    while (video.received.length && now - video.received[0] > 1500) video.received.shift();
    const fps = video.received.length / 1.5;
    const live = video.request && video.lastImage >= video.request.started && now - video.lastImage < 1800;
    const level = live ? (fps >= 24 ? 4 : fps >= 15 ? 3 : fps >= 6 ? 2 : 1) : 0;
    const signal = $('homeSignal');
    signal.dataset.level = level;
    const rate = live ? fps.toFixed(1) + ' fps' : '— fps';
    signal.parentElement.title = live ? '휴대폰 영상 수신: ' + rate : '영상 프레임 수신 상태';
    set('homeVideoFps', rate);
    const status = live ? (level < 3 ? '영상 수신 느림' : '실시간 영상')
      : video.displayed ? '영상 재연결 중 · 마지막 화면' : '영상 대기';
    set('homeVideoStatus', status);
    $('homeVideoWait').hidden = !!video.displayed;
    set('homeVideoWait', cameras[video.selected].label + (video.busy ? ' 카메라 사용 중' : ' 카메라 연결 대기'));
  }

  function syncVideo() {
    if (!isVisible()) {
      if (video.request || video.pending || video.displayed) stopVideo(true);
      return;
    }
    const now = performance.now();
    if (video.request && now - Math.max(video.lastFrame, video.request.started) > 3000) {
      stopVideo();
      video.retryAt = now + 650;
    }
    if (!video.request && now >= video.retryAt && lastSnapshot && !lastSnapshot.demo) {
      const request = {controller: new AbortController(), started: now};
      video.request = request;
      readCameraFrames(cameras[video.selected].path, request.controller.signal, frame => showFrame(frame, request))
        .then(code => { if (video.request === request) video.busy = code === 409; })
        .catch(() => {}).finally(() => {
          if (video.request !== request) return;
          stopVideo();
          video.retryAt = performance.now() + 650;
          renderVideoStatus(performance.now());
        });
    }
    renderVideoStatus(now);
  }

  for (const slot of frames) {
    slot.image.addEventListener('load', () => {
      if (video.pending !== slot || slot.image.currentSrc !== slot.url || !slot.image.naturalWidth) return;
      const first = !video.displayed || !video.request || video.lastImage < video.request.started;
      clearFrame(video.displayed);
      video.displayed = slot;
      video.pending = null;
      video.lastImage = slot.receivedAt;
      slot.image.hidden = false;
      if (first) renderVideoStatus(performance.now());
    });
    slot.image.addEventListener('error', () => {
      if (video.pending !== slot || !slot.image.complete || slot.image.naturalWidth) return;
      clearFrame(slot);
      video.pending = null;
    });
  }

  for (const button of buttons) button.addEventListener('click', () => {
    if (video.selected === button.dataset.homeCamera) return;
    stopVideo(true);
    video.selected = button.dataset.homeCamera;
    video.retryAt = 0;
    video.busy = false;
    for (const {image} of frames) image.alt = cameras[video.selected].label + ' 카메라 실시간 영상';
    for (const choice of buttons) choice.setAttribute('aria-pressed', String(choice === button));
    syncVideo();
  });
  document.addEventListener('argo:status', e => {
    lastSnapshot = e.detail;
    if (isVisible()) { render(e.detail); syncVideo(); }
  });
  document.addEventListener('argo:tab', () => {
    if (isVisible() && lastSnapshot !== undefined) render(lastSnapshot);
    syncVideo();
  });
  document.addEventListener('visibilitychange', () => {
    if (isVisible() && lastSnapshot !== undefined) render(lastSnapshot);
    syncVideo();
  });
  new ResizeObserver(drawMap).observe(canvas);
  setInterval(syncVideo, 500);
}
