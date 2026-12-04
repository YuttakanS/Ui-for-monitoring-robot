/* Calibration page: reads RSS lines (robot.ino with mode = 3), averages them at
 * known poses and fits PtxGamma with calib-model.js. */
(function () {
  'use strict';
  var C = window.RACalib;
  var BAUD = 115200;
  var SPREAD_MAX = 0.05;   // > 5 % movement while recording = warn
  var RMS_MAX = 0.10, BIAS_MAX = 0.05;
  var STORE = 'ra.calib.poses';

  function $(id) { return document.getElementById(id); }
  var el = {
    connect: $('btnConnect'), wifiBtn: $('btnWifi'), wifiHost: $('wifiHost'), demo: $('btnDemo'), dot: $('statusDot'), status: $('statusText'), rate: $('rate'),
    notice: $('notice'), noticeText: $('noticeText'),
    form: $('poseForm'), x: $('inX'), y: $('inY'), th: $('inTh'), z: $('inZ'), n: $('inN'), record: $('btnRecord'),
    bar: $('progressBar'), recText: $('recText'), presets: $('presets'),
    live: $('liveTable').tBodies[0], lastRaw: $('lastRaw'),
    poses: $('poseTable').tBodies[0], poseCount: $('poseCount'), poseEmpty: $('poseEmpty'),
    exp: $('btnExport'), imp: $('fileImport'), clear: $('btnClear'),
    fit: $('fitTable').tBodies[0], fwLine: $('fwLine'), copy: $('btnCopy'), litGrid: $('litGrid')
  };
  var LIT_STORE = 'ra.calib.lit.v2'; // new key with all 9 LEDs (2026-11-25): old 4-LED choices are ignored

  // theme chosen on the main page
  try {
    var th = localStorage.getItem('ra.theme');
    if (th === 'light' || th === 'dark') document.documentElement.setAttribute('data-theme', th);
  } catch (e) { /* storage unavailable */ }

  var state = {
    source: 'idle',          // idle | serial | wifi | demo
    wifiUp: false,           // WiFi event stream open
    poses: [],
    rec: null,               // { pose, need, lines }
    rssTimes: [],            // arrival times of RSS lines (rate)
    quadLines: 0, rssLines: 0, connectedAt: 0,
    demoTruth: null,
    lit: C.DEFAULT_LIT.slice() // LED numbers in use
  };
  try {
    var savedLit = JSON.parse(localStorage.getItem(LIT_STORE) || 'null');
    if (Array.isArray(savedLit)) state.lit = savedLit.filter(function (n) { return n >= 0 && n < C.N_LED; });
  } catch (e) { /* storage unavailable or bad JSON */ }
  function isLit(led) { return state.lit.indexOf(led) >= 0; }

  try { state.poses = JSON.parse(localStorage.getItem(STORE) || '[]') || []; } catch (e) { state.poses = []; }
  // Poses recorded in Demo carry demo: true. They are not stored, not
  // exported, never replace a measured pose, go when Demo stops, and while
  // there are any the fit uses only them (the demo's made-up gammas) and the
  // firmware line cannot be copied.
  function realPoses() { return state.poses.filter(function (p) { return !p.demo; }); }
  function demoPoses() { return state.poses.filter(function (p) { return p.demo; }); }
  function savePoses() {
    try { localStorage.setItem(STORE, JSON.stringify(realPoses())); } catch (e) { /* storage unavailable */ }
  }

  function showNotice(text) { el.noticeText.textContent = text || ''; el.notice.hidden = !text; }
  function td(text, cls) { var c = document.createElement('td'); c.textContent = text; if (cls) c.className = cls; return c; }
  function pct(v, signed) { return v === null || v === undefined ? '—' : (signed && v > 0 ? '+' : '') + (v * 100).toFixed(1) + '%'; }
  // z = height of the robot base above the floor (cm), 0 when not given
  function samePose(a, b) {
    return a.x === b.x && a.y === b.y && (a.theta || 0) === (b.theta || 0) && (a.z || 0) === (b.z || 0);
  }
  function poseLabel(p) { return '(' + p.x + ', ' + p.y + (p.z ? ', z = ' + p.z : '') + ')'; }

  /* ---------- status ---------- */
  function setSource(src) {
    state.source = src;
    el.connect.textContent = src === 'serial' ? 'ตัดการเชื่อมต่อ' : 'เชื่อมต่อ Serial';
    el.wifiBtn.textContent = src === 'wifi' ? 'ตัด WiFi' : 'เชื่อมต่อ WiFi';
    el.demo.textContent = src === 'demo' ? 'หยุด Demo' : 'Demo';
    el.demo.disabled = src === 'serial' || src === 'wifi';
    el.connect.disabled = src === 'demo' || src === 'wifi';
    el.wifiBtn.disabled = src === 'demo' || src === 'serial';
    el.wifiHost.disabled = src === 'wifi';
    pdReset();
    if (src === 'idle') cancelRec();
    updateStatus();
  }
  function updateStatus() {
    var now = performance.now();
    state.rssTimes = state.rssTimes.filter(function (t) { return now - t < 5000; });
    var hz = state.rssTimes.length / 5;
    el.rate.textContent = (hz < 10 ? hz.toFixed(1) : Math.round(hz)) + ' Hz';
    var live = state.source === 'serial' || state.source === 'wifi';
    var up = state.source === 'serial' || state.wifiUp;
    el.dot.className = 'dot' + (live ? (up && state.rssLines ? ' on' : ' warn') : state.source === 'demo' ? ' demo' : '');
    el.status.textContent = state.source === 'wifi' && !state.wifiUp ? 'กำลังติดต่อหุ่นทาง WiFi…'
      : live ? (state.rssLines ? 'เชื่อมต่อแล้ว' + (state.source === 'wifi' ? ' (WiFi)' : '') : 'เชื่อมต่อแล้ว รอบรรทัด RSS')
      : state.source === 'demo' ? 'Demo (ข้อมูลจำลอง)' : 'ยังไม่เชื่อมต่อ';
    el.record.disabled = state.source === 'idle' && !state.rec;
    if (!state.rec) el.recText.textContent = state.source === 'idle' ? 'เชื่อมต่อบอร์ดหรือกด Demo ก่อน' : 'พร้อมเก็บค่า';
    // a board in mode 2 sends only Quadrant lines
    if (live && up && !state.rssLines && now - state.connectedAt > 3000) {
      showNotice(state.quadLines
        ? 'บอร์ดส่งแต่บรรทัดพิกัด ไม่มีบรรทัด RSS: firmware นี้ไม่รับคำสั่ง MODE 3 ให้ตั้ง mode = 3 ใน robot.ino แล้ว upload ใหม่'
        : 'ยังไม่มีข้อมูลจากบอร์ด: ตรวจว่า upload firmware แล้ว และไม่มีโปรแกรมอื่นเปิดพอร์ตอยู่');
    }
  }
  setInterval(updateStatus, 1000);

  /* ---------- incoming lines ---------- */
  function onLine(raw) {
    var line = raw.trim();
    if (!line) return;
    el.lastRaw.textContent = line.length > 160 ? line.slice(0, 160) + '…' : line;
    var rss = C.parseRssLine(line);
    if (rss) { onRss(rss); return; }
    if (/^Quadrant/i.test(line)) state.quadLines++;
  }

  function onRss(rss) {
    if (!state.rssLines && (state.source === 'serial' || state.source === 'wifi')) showNotice('');
    state.rssLines++;
    state.rssTimes.push(performance.now());
    renderLive(rss);
    pdPush(rss);
    var r = state.rec;
    if (!r) return;
    r.lines.push(rss);
    el.bar.style.width = (100 * r.lines.length / r.need) + '%';
    el.recText.textContent = 'กำลังเก็บ ' + poseLabel(r.pose) + ' ' + r.lines.length + ' / ' + r.need + ' บรรทัด';
    if (r.lines.length >= r.need) finishRec();
  }

  function renderLive(rss) {
    var rows = [];
    for (var led = 0; led < C.N_LED; led++) {
      var row = C.ROW_LED.indexOf(led), lit = isLit(led);
      var tr = document.createElement('tr');
      tr.appendChild(td('LED ' + led + (lit ? '' : ' (ไม่ใช้)'), lit ? '' : 'off'));
      for (var l = 0; l < C.N_PD; l++) tr.appendChild(td(rss[row * C.N_PD + l].toFixed(4), lit ? '' : 'off'));
      rows.push(tr);
    }
    el.live.replaceChildren.apply(el.live, rows);
  }

  /* ---------- photodiode wire check ---------- */
  // Light of each photodiode summed over the lit LEDs (pdTotals()), as PD0 and
  // as PD1 / PD0, PD2 / PD0, smoothed over PD_SMOOTH lines and shown as % of a
  // reference taken with the robot still. A loose wire shows as one ratio
  // dropping or jumping while the wire is touched. Optional beep, so the user
  // can watch the wires rather than the screen.
  var PD_SMOOTH = 5, PD_BASE_LINES = 20, PD_SPAN = 30000, PD_ALERT = 0.15, PD_MIN_WINDOW = 10000;
  var pd = { recent: [], baseAcc: [], base: null, hist: [], lastBeep: 0, audio: null, drawPending: false };
  var pdEl = {
    beep: $('pdBeep'), base: $('btnPdBase'), chart: $('pdChart'), note: $('pdNote'),
    val: [$('pdVal0'), $('pdVal1'), $('pdVal2')], min: [$('pdMin0'), $('pdMin1'), $('pdMin2')]
  };
  function pdReset() {
    pd.recent = []; pd.baseAcc = []; pd.base = null; pd.hist = [];
    pdRender();
  }
  function pdPush(rss) {
    var s = C.pdTotals(rss);
    if (!(s[0] > 0.02)) return;                 // no light on PD0: nothing to compare with
    pd.recent.push([s[0], s[1] / s[0], s[2] / s[0]]);
    if (pd.recent.length > PD_SMOOTH) pd.recent.shift();
    var m = [0, 1, 2].map(function (i) {
      return pd.recent.reduce(function (a, v) { return a + v[i]; }, 0) / pd.recent.length;
    });
    pd.last = m;
    if (!pd.base) {
      pd.baseAcc.push(m);
      if (pd.baseAcc.length >= PD_BASE_LINES) pd.base = [0, 1, 2].map(function (i) {
        return pd.baseAcc.reduce(function (a, v) { return a + v[i]; }, 0) / pd.baseAcc.length;
      });
    }
    if (pd.base) {
      var now = performance.now(), rel = m.map(function (v, i) { return v / pd.base[i]; });
      pd.hist.push({ t: now, rel: rel });
      while (pd.hist.length && now - pd.hist[0].t > PD_SPAN) pd.hist.shift();
      if (pdEl.beep.checked && rel.some(function (v) { return Math.abs(v - 1) > PD_ALERT; }) && now - pd.lastBeep > 250) {
        pd.lastBeep = now;
        pdBeep();
      }
    }
    if (!pd.drawPending) {
      pd.drawPending = true;
      requestAnimationFrame(function () { pd.drawPending = false; pdRender(); });
    }
  }
  function pdBeep() {
    var a = pd.audio;
    if (!a) return;
    try {
      var o = a.createOscillator(), g = a.createGain();
      o.frequency.value = 880; g.gain.value = 0.15;
      o.connect(g); g.connect(a.destination);
      o.start(); o.stop(a.currentTime + 0.08);
    } catch (e) { /* audio unavailable */ }
  }
  pdEl.beep.addEventListener('change', function () {
    // browsers allow sound only after a click: create the audio here
    if (pdEl.beep.checked && !pd.audio) {
      try { pd.audio = new (window.AudioContext || window.webkitAudioContext)(); } catch (e) { pd.audio = null; }
    }
    if (pd.audio && pd.audio.state === 'suspended') pd.audio.resume();
    if (pdEl.beep.checked) pdBeep();   // one beep now, so the user knows it works
  });
  pdEl.base.addEventListener('click', function () {
    if (!pd.last) return;
    pd.base = pd.last.slice(); pd.hist = [];
    pdRender();
  });

  function pdRender() {
    var now = performance.now(), live = state.source !== 'idle';
    pdEl.base.disabled = !pd.last || !live;
    for (var i = 0; i < 3; i++) {
      var h = pd.hist.length ? pd.hist[pd.hist.length - 1].rel[i] : null;
      pdEl.val[i].textContent = h === null ? '—' : (100 * h).toFixed(0) + '%';
      pdEl.val[i].classList.toggle('bad', h !== null && Math.abs(h - 1) > PD_ALERT);
      var recent = pd.hist.filter(function (e) { return now - e.t <= PD_MIN_WINDOW; }).map(function (e) { return e.rel[i]; });
      pdEl.min[i].textContent = recent.length
        ? 'ใน 10 วินาที: ต่ำสุด ' + (100 * Math.min.apply(null, recent)).toFixed(0) + '% · สูงสุด ' + (100 * Math.max.apply(null, recent)).toFixed(0) + '%'
        : '';
    }
    pdEl.note.textContent = !live ? 'เชื่อมต่อบอร์ดหรือกด Demo ก่อน'
      : !pd.last ? 'รอบรรทัด RSS…'
      : !pd.base ? 'วางหุ่นนิ่ง ๆ กำลังจำค่าอ้างอิง… (' + pd.baseAcc.length + ' / ' + PD_BASE_LINES + ' บรรทัด)'
      : 'ค่าอ้างอิง (100%): PD0 ' + pd.base[0].toFixed(3) + ' · PD1 ÷ PD0 ' + pd.base[1].toFixed(3) + ' · PD2 ÷ PD0 ' + pd.base[2].toFixed(3);
    pdDraw(now);
  }

  function pdDraw(now) {
    var cv = pdEl.chart, dpr = window.devicePixelRatio || 1;
    var w = cv.clientWidth, hgt = cv.clientHeight;
    if (!w || !hgt) return;
    if (cv.width !== Math.round(w * dpr) || cv.height !== Math.round(hgt * dpr)) { cv.width = Math.round(w * dpr); cv.height = Math.round(hgt * dpr); }
    var ctx = cv.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, hgt);
    var css = getComputedStyle(document.documentElement);
    function col(name) { return css.getPropertyValue(name).trim() || '#888'; }
    var L = 44, R = 8, T = 8, B = 22, LO = 0.5, HI = 1.3;
    function y(v) { return T + (HI - Math.max(LO, Math.min(HI, v))) / (HI - LO) * (hgt - T - B); }
    function x(t) { return L + (1 - (now - t) / PD_SPAN) * (w - L - R); }
    ctx.font = '11px system-ui, sans-serif';
    ctx.fillStyle = col('--muted'); ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
    [0.5, 0.7, 0.85, 1, 1.15, 1.3].forEach(function (v) {
      ctx.strokeStyle = col('--axis'); ctx.lineWidth = 1;
      ctx.setLineDash(v === 0.85 || v === 1.15 ? [4, 3] : []);
      ctx.globalAlpha = v === 1 ? 1 : 0.6;
      ctx.beginPath(); ctx.moveTo(L, y(v)); ctx.lineTo(w - R, y(v)); ctx.stroke();
      ctx.globalAlpha = 1;
      ctx.fillText((100 * v).toFixed(0) + '%', L - 6, y(v));
    });
    ctx.setLineDash([]);
    ctx.textAlign = 'center'; ctx.textBaseline = 'alphabetic';
    [30, 20, 10, 0].forEach(function (s) {
      ctx.textAlign = s ? 'center' : 'right';   // keep "now" inside the canvas
      ctx.fillText(s ? '−' + s + ' s' : 'ตอนนี้', x(now - s * 1000), hgt - 6);
    });
    ['--text2', '--s1', '--s3'].forEach(function (name, i) {
      if (pd.hist.length < 2) return;
      ctx.strokeStyle = col(name); ctx.lineWidth = i ? 2 : 1.5;
      ctx.beginPath();
      pd.hist.forEach(function (e, n) { var px = x(e.t), py = y(e.rel[i]); if (n) ctx.lineTo(px, py); else ctx.moveTo(px, py); });
      ctx.stroke();
    });
  }
  window.addEventListener('resize', function () { pdDraw(performance.now()); });

  /* ---------- recording ---------- */
  function readPose() {
    var p = { x: parseFloat(el.x.value), y: parseFloat(el.y.value), theta: parseFloat(el.th.value), z: parseFloat(el.z.value) };
    var n = parseInt(el.n.value, 10);
    if (isNaN(p.x) || isNaN(p.y) || isNaN(p.theta) || isNaN(p.z)) return { error: 'กรอก x, y, θ และ z เป็นตัวเลข' };
    if (p.z < 0) return { error: 'z ฐานหุ่นต้องไม่ติดลบ (0 = วางบนพื้น)' };
    if (!(n >= 5 && n <= 200)) return { error: 'จำนวนบรรทัดต้องอยู่ระหว่าง 5 ถึง 200' };
    return { pose: p, n: n };
  }

  function startRec() {
    var r = readPose();
    if (r.error) { el.recText.textContent = r.error; return; }
    state.rec = { pose: r.pose, need: r.n, lines: [] };
    el.record.textContent = 'ยกเลิก';
    el.record.classList.remove('primary');
    el.bar.style.width = '0';
    el.recText.textContent = 'กำลังเก็บ ' + poseLabel(r.pose) + ' รอบรรทัดแรก…';
  }

  function cancelRec(msg) {
    if (!state.rec) return;
    state.rec = null;
    el.record.textContent = 'เก็บจุดนี้';
    el.record.classList.add('primary');
    el.bar.style.width = '0';
    if (msg) el.recText.textContent = msg;
  }

  function finishRec() {
    var r = state.rec;
    var avg = C.averageRss(r.lines);
    var pose = { x: r.pose.x, y: r.pose.y, theta: r.pose.theta, z: r.pose.z, n: avg.n, spread: avg.spread, rss: avg.rss };
    if (state.source === 'demo') pose.demo = true;
    var i = state.poses.findIndex(function (p) { return !p.demo === !pose.demo && samePose(p, pose); });
    if (i >= 0) state.poses[i] = pose; else state.poses.push(pose);
    savePoses();
    var warn = C.checkPose(pose.rss, state.lit);
    cancelRec('เก็บ ' + poseLabel(pose) + ' แล้ว' + (i >= 0 ? ' (แทนค่าเก่า)' : '') +
      (avg.spread > SPREAD_MAX ? ' · ค่าแกว่ง ' + pct(avg.spread) + ' หุ่นขยับหรือเปล่า? เก็บซ้ำได้' : '') +
      (warn.length ? ' · มีคำเตือน ดูในตาราง' : ''));
    renderAll();
  }

  el.form.addEventListener('submit', function (e) {
    e.preventDefault();
    if (state.rec) cancelRec('ยกเลิกแล้ว'); else startRec();
  });

  /* ---------- which LEDs are lit (picker laid out like the real grid) ---------- */
  var GRID = [8, 7, 6, 5, 4, 3, 2, 1, 0];
  GRID.forEach(function (led) {
    var b = document.createElement('button');
    b.type = 'button';
    b.className = 'btn led-btn';
    b.dataset.led = led;
    b.innerHTML = '<span class="led-dot" aria-hidden="true"></span>LED ' + led;
    b.addEventListener('click', function () {
      var i = state.lit.indexOf(led);
      if (i >= 0) state.lit.splice(i, 1); else state.lit.push(led);
      state.lit.sort();
      try { localStorage.setItem(LIT_STORE, JSON.stringify(state.lit)); } catch (e) { /* storage unavailable */ }
      sendLit();
      renderLit();
      renderAll();
    });
    el.litGrid.appendChild(b);
  });
  function renderLit() {
    var btns = el.litGrid.children;
    for (var i = 0; i < btns.length; i++)
      btns[i].setAttribute('aria-pressed', isLit(+btns[i].dataset.led) ? 'true' : 'false');
  }
  // bring the firmware's LED_ON in line with the picker
  function sendLit() {
    for (var led = 0; led < C.N_LED; led++) send('LED ' + led + ' ' + (isLit(led) ? 1 : 0) + '\n');
  }

  /* ---------- suggested poses (follow the lit LEDs) ---------- */
  function renderPresets() {
    var rows = C.presetPoses(state.lit).map(function (p) {
      var b = document.createElement('button');
      b.type = 'button';
      b.className = 'btn small';
      b.textContent = '(' + p.x + ', ' + p.y + ')';
      // done at any z (the robot may stand on a beam there)
      b.classList.toggle('done', state.poses.some(function (q) { return samePose(q, { x: p.x, y: p.y, theta: 0, z: q.z }); }));
      b.addEventListener('click', function () { el.x.value = p.x; el.y.value = p.y; el.th.value = 0; });
      return b;
    });
    el.presets.replaceChildren.apply(el.presets, rows);
  }

  /* ---------- tables ---------- */
  function warnText(pose) {
    return C.checkPose(pose.rss, state.lit).map(function (w) {
      return w.kind === 'zero' ? 'LED ' + w.led + ' อ่านได้ 0' : 'LED ' + w.led + ' ยังเปิดใน firmware';
    }).join(', ');
  }

  function renderPoses() {
    var rows = state.poses.map(function (p, i) {
      var tr = document.createElement('tr');
      tr.appendChild(td(String(i + 1)));
      tr.appendChild(td(String(p.x)));
      tr.appendChild(td(String(p.y)));
      tr.appendChild(td(String(p.theta || 0)));
      tr.appendChild(td(String(p.z || 0)));
      tr.appendChild(td(p.n ? String(p.n) : '—'));
      tr.appendChild(td(p.spread !== undefined ? pct(p.spread) : '—', p.spread > SPREAD_MAX ? 'bad' : ''));
      var w = warnText(p);
      if (p.demo) w = 'จำลอง (Demo)' + (w ? ', ' + w : '');
      tr.appendChild(td(w || '—', w && !p.demo ? 'bad' : ''));
      var c = document.createElement('td'), b = document.createElement('button');
      b.type = 'button'; b.className = 'btn small'; b.textContent = 'ลบ';
      b.addEventListener('click', function () { state.poses.splice(i, 1); savePoses(); renderAll(); });
      c.appendChild(b); tr.appendChild(c);
      return tr;
    });
    el.poses.replaceChildren.apply(el.poses, rows);
    el.poseEmpty.hidden = state.poses.length > 0;
    el.poseCount.textContent = state.poses.length ? '(' + state.poses.length + ' จุด)' : '';
    el.clear.disabled = !state.poses.length;
    el.exp.disabled = !state.poses.length || demoPoses().length > 0;   // nothing simulated leaves the page
  }

  function renderFit() {
    var demoCols = document.querySelectorAll('.demo-col');
    for (var d = 0; d < demoCols.length; d++) demoCols[d].hidden = !state.demoTruth;
    if (!state.poses.length) {
      el.fit.replaceChildren();
      el.fwLine.textContent = 'เก็บค่าอย่างน้อย 1 จุดก่อน (แนะนำ ' + C.presetPoses(state.lit).length + ' จุด)';
      el.copy.disabled = true;
      return;
    }
    // gamma together with PD_GAIN and RSS_OFFSET (fixed at the firmware
    // values when there are too few poses to fit them)
    var demo = demoPoses(), used = demo.length ? demo : state.poses;
    var fit = C.fitModel(used, { leds: state.lit }), res = fit.leds;
    var rows = [];
    // show in LED number order
    for (var led = 0; led < C.N_LED; led++) {
      var row = C.ROW_LED.indexOf(led), r = res[row], old = C.CURRENT_GAMMA[row];
      var tr = document.createElement('tr');
      tr.appendChild(td('LED ' + led));
      if (r.gamma === null) {
        var why = r.skipped === 'off' ? 'ไม่ใช้' : r.skipped === 'no signal' ? 'ไม่มีสัญญาณ' : 'ข้อมูลน้อยไป';
        tr.appendChild(td(why, r.skipped === 'off' ? 'off' : 'bad'));
        tr.appendChild(td(old.toFixed(3), 'off'));
        for (var k = 0; k < 6; k++) tr.appendChild(td('—', 'off'));
      } else {
        tr.appendChild(td(r.gamma.toFixed(3)));
        tr.appendChild(td(old.toFixed(3)));
        tr.appendChild(td(pct(r.gamma / old - 1, true)));
        tr.appendChild(td(String(r.n)));
        tr.appendChild(td(pct(r.rmsRel), r.rmsRel > RMS_MAX ? 'bad' : ''));
        r.pdBias.forEach(function (b) { tr.appendChild(td(pct(b, true), b !== null && Math.abs(b) > BIAS_MAX ? 'bad' : '')); });
      }
      if (state.demoTruth) tr.appendChild(td(isLit(led) ? state.demoTruth[row].toFixed(3) : '—'));
      rows.push(tr);
    }
    el.fit.replaceChildren.apply(el.fit, rows);
    el.fwLine.textContent = (demo.length ? '// ข้อมูลจำลอง (Demo) ' + demo.length + ' จุด: ห้ามใส่ใน firmware (จุดที่วัดจริงไม่ได้ใช้ในการคำนวณนี้)\n' : '') +
      C.firmwareLines(fit) + (fit.fitted ? '' :
      '\n// PD_GAIN / RSS_OFFSET: ค่าเดิมใน firmware (ต้องมีอย่างน้อย 4 จุดจึงจะคำนวณใหม่)');
    el.copy.disabled = demo.length > 0;
  }

  function renderAll() { renderPoses(); renderPresets(); renderFit(); }

  /* ---------- CSV ---------- */
  function stamp(d) {
    function p2(n) { return (n < 10 ? '0' : '') + n; }
    return d.getFullYear() + p2(d.getMonth() + 1) + p2(d.getDate()) + '_' + p2(d.getHours()) + p2(d.getMinutes()) + p2(d.getSeconds());
  }
  el.exp.addEventListener('click', function () {
    if (demoPoses().length) return;
    var blob = new Blob([C.posesToCsv(realPoses())], { type: 'text/csv;charset=utf-8' });
    var url = URL.createObjectURL(blob), a = document.createElement('a');
    a.href = url; a.download = 'ra_calib_' + stamp(new Date()) + '.csv';
    document.body.appendChild(a); a.click(); a.remove();
    setTimeout(function () { URL.revokeObjectURL(url); }, 2000);
  });
  el.imp.addEventListener('change', function () {
    var f = el.imp.files[0];
    if (!f) return;
    f.text().then(function (text) {
      var r = C.csvToPoses(text);
      r.poses.forEach(function (p) {
        var i = state.poses.findIndex(function (q) { return !q.demo && samePose(q, p); });
        if (i >= 0) state.poses[i] = p; else state.poses.push(p);
      });
      savePoses(); renderAll();
      showNotice(r.errors.length ? 'Import ' + r.poses.length + ' จุด, อ่านไม่ได้: ' + r.errors.join(', ') : '');
      if (!r.errors.length) el.recText.textContent = 'Import ' + r.poses.length + ' จุดแล้ว';
      el.imp.value = '';
    });
  });
  el.clear.addEventListener('click', function () {
    if (!confirm('ลบจุดที่เก็บไว้ทั้งหมด ' + state.poses.length + ' จุด? (export CSV ไว้ก่อนถ้ายังต้องใช้)')) return;
    state.poses = []; savePoses(); renderAll();
  });
  el.copy.addEventListener('click', function () {
    var text = el.fwLine.textContent;
    var done = function () { el.copy.textContent = 'Copy แล้ว ✓'; setTimeout(function () { el.copy.textContent = 'Copy บรรทัด firmware'; }, 1500); };
    if (navigator.clipboard && navigator.clipboard.writeText) navigator.clipboard.writeText(text).then(done, selectLine);
    else selectLine();
  });
  function selectLine() {
    var range = document.createRange(); range.selectNodeContents(el.fwLine);
    var sel = window.getSelection(); sel.removeAllRanges(); sel.addRange(range);
  }

  /* ---------- serial ---------- */
  var port = null, reader = null, keepReading = false, sendChain = Promise.resolve();

  function splitter(onLine) {
    var buf = '';
    return function (chunk) {
      buf += chunk;
      var parts = buf.split(/\r\n|\n|\r/);
      buf = parts.pop();
      if (buf.length > 4096) buf = '';
      parts.forEach(onLine);
    };
  }

  function send(text) {
    if (state.source === 'wifi') { if (wifi) wifi.send(text); return; }
    var p = port;
    if (!p || !p.writable) return;
    sendChain = sendChain.then(async function () {
      var w = p.writable.getWriter();
      try { await w.write(new TextEncoder().encode(text)); } finally { w.releaseLock(); }
    }).catch(function () { /* port gone */ });
  }

  async function connect() {
    if (!navigator.serial) { showNotice('Browser นี้ไม่รองรับ Web Serial ใช้ Chrome หรือ Edge'); return; }
    var p;
    try { p = await navigator.serial.requestPort(); } catch (e) { return; }
    try { await p.open({ baudRate: BAUD }); } catch (e) {
      showNotice(e && (e.name === 'NetworkError' || e.name === 'InvalidStateError')
        ? 'พอร์ตถูกใช้อยู่: ปิดหน้า Position Monitor หรือ Serial Monitor ก่อน'
        : 'เปิดพอร์ตไม่ได้: ' + (e && e.message ? e.message : e));
      return;
    }
    try { await p.setSignals({ dataTerminalReady: true }); } catch (e) { /* not fatal */ }
    port = p; keepReading = true;
    state.rssLines = 0; state.quadLines = 0; state.connectedAt = performance.now();
    showNotice('');
    setSource('serial');
    readLoop();
    send('MODE 3\n');  // RSS lines for this page, position lines for the monitor
    sendLit();
  }

  async function readLoop() {
    var decoder = new TextDecoder(), split = splitter(onLine), p = port;
    while (p.readable && keepReading) {
      reader = p.readable.getReader();
      try {
        for (;;) {
          var r = await reader.read();
          if (r.done) break;
          split(decoder.decode(r.value, { stream: true }));
        }
      } catch (e) { /* recoverable errors loop again; a pulled cable ends it */ }
      finally { reader.releaseLock(); reader = null; }
    }
    var lost = keepReading;
    keepReading = false;
    try { await p.close(); } catch (e) { /* already gone */ }
    if (port === p) port = null;
    if (state.source === 'serial') setSource('idle');
    if (lost) showNotice('การเชื่อมต่อหลุด: เสียบสายแล้วกดเชื่อมต่อใหม่ (จุดที่เก็บแล้วยังอยู่)');
  }

  async function disconnect() {
    keepReading = false;
    if (reader) { try { await reader.cancel(); } catch (e) { /* ignore */ } }
  }

  el.connect.addEventListener('click', function () { if (state.source === 'serial') disconnect(); else connect(); });

  /* ---------- WiFi (task #3): the robot's access point, wifi-link.js ---------- */
  var wifi = null;
  function connectWifi() {
    var host = el.wifiHost.value;
    if (!RAWifi.normalizeHost(host)) { showNotice('ที่อยู่หุ่นไม่ถูกต้อง: ' + host + ' (ตัวอย่าง 192.168.42.1)'); return; }
    RAWifi.saveHost(host);
    state.rssLines = 0; state.quadLines = 0; state.connectedAt = performance.now(); state.wifiUp = false;
    showNotice('');
    var link = RAWifi.openWifi(host, {
      onLine: onLine,
      onOpen: function () {
        if (wifi !== link) return;
        state.wifiUp = true; state.connectedAt = performance.now();
        showNotice('');
        send('MODE 3\n');  // RSS and position lines (the robot may have restarted)
        sendLit();
        updateStatus();
      },
      onError: function (kind) {
        if (wifi !== link) return;
        state.wifiUp = false;
        if (kind === 'closed') {
          disconnectWifi();
          showNotice('หุ่นที่ ' + link.base + ' ไม่ตอบเป็นข้อมูลที่อ่านได้: ตรวจที่อยู่ แล้วกดเชื่อมต่อ WiFi ใหม่');
        } else {
          showNotice('ติดต่อหุ่นที่ ' + link.base + ' ไม่ได้: ตรวจว่าคอมต่อ WiFi ของหุ่น (เช่น RA-Robot) อยู่ กำลังลองใหม่เอง… (จุดที่เก็บแล้วยังอยู่)');
        }
        updateStatus();
      }
    });
    wifi = link;
    setSource('wifi');
  }
  function disconnectWifi() {
    if (wifi) wifi.close();
    wifi = null;
    state.wifiUp = false;
    if (state.source === 'wifi') setSource('idle');
  }
  el.wifiHost.value = RAWifi.savedHost();
  el.wifiBtn.addEventListener('click', function () { if (state.source === 'wifi') disconnectWifi(); else connectWifi(); });
  el.wifiHost.addEventListener('keydown', function (e) {
    if (e.key === 'Enter' && state.source === 'idle') { e.preventDefault(); connectWifi(); }
  });

  /* ---------- demo: RSS lines from the model at the pose in the form ---------- */
  var demoTimer = null;
  function startDemo() {
    // made-up "true" gammas within +-15 % of the current ones; the fit should find them
    state.demoTruth = C.CURRENT_GAMMA.map(function (g, row) {
      return +(g * (0.85 + 0.3 * Math.random())).toFixed(3);
    });
    state.rssLines = 0;
    setSource('demo');
    showNotice('');
    renderFit();
    demoTimer = setInterval(function () {
      var x = parseFloat(el.x.value) || 0, y = parseFloat(el.y.value) || 0, t = parseFloat(el.th.value) || 0;
      var z = parseFloat(el.z.value) || 0;
      var h = C.modelRow({ x: x, y: y, theta: t, z: z });
      var rss = h.map(function (hv, i) {
        var row = Math.floor(i / C.N_PD), g = state.demoTruth[row];
        return isLit(C.ROW_LED[row]) ? g * hv * (1 + 0.02 * (Math.random() - 0.5)) : 0;
      });
      onLine(C.formatRssLine(rss));
    }, 150);
  }
  function stopDemo() {
    clearInterval(demoTimer); demoTimer = null;
    state.demoTruth = null;
    state.poses = realPoses();   // simulated poses go with the demo
    setSource('idle');
    renderAll();
  }
  el.demo.addEventListener('click', function () { if (state.source === 'demo') stopDemo(); else startDemo(); });

  if (!navigator.serial) showNotice('Browser นี้ไม่รองรับ Web Serial ใช้ Chrome หรือ Edge (WiFi และปุ่ม Demo ยังใช้ได้)');
  renderLit();
  renderLive(new Array(C.N_LED * C.N_PD).fill(0));
  setSource('idle');
  renderAll();
})();
