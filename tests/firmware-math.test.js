// Run: node --test tests/
// Checks the arithmetic behind the speed-up of firmware/robot/robot.ino: the
// table demodulation and the one-measurement-at-a-time EKF update, written
// here in JS the same way as in the .ino. They show that the faster methods
// give the same numbers as the ones they replace; they do not compile or run
// the C++ itself.
'use strict';
var test = require('node:test');
var assert = require('node:assert/strict');
var fs = require('node:fs');
var path = require('node:path');
var C = require('../web/js/calib-model.js');

var INO = fs.readFileSync(path.join(__dirname, '..', 'firmware', 'robot', 'robot.ino'), 'utf8')
  .replace(/\/\/.*$/gm, '');
function inoInt(name) {
  var m = new RegExp('const int ' + name + ' = (\\d+);').exec(INO);
  assert.ok(m, name + ' not found in robot.ino');
  return +m[1];
}
function rng(seed) { return function () { seed = (seed * 1664525 + 1013904223) >>> 0; return seed / 4294967296; }; }

var N = inoInt('N'), FS = inoInt('samplingFreq'), F_STEP = inoInt('F_STEP'), LUT_SCALE = inoInt('LUT_SCALE');
var LUT_N = FS / F_STEP;
var FREF = /const float Fref\[N_LED\] = \{([^}]*)\}/.exec(INO)[1].split(',').map(parseFloat);

test('the demodulation table fits the LED frequencies and the sample window', function () {
  assert.match(INO, /const int LUT_N = samplingFreq \/ F_STEP;/);
  assert.equal(FS % F_STEP, 0);
  assert.equal(N % LUT_N, 0, 'the window must hold whole table periods');
  assert.equal(FREF.length, 9);
  FREF.forEach(function (f) { assert.equal(f % F_STEP, 0, f + ' Hz is not a multiple of F_STEP'); });
  assert.ok(LUT_SCALE <= 16384, 'sample (10 bit) * table must fit in int32, table in int16');
});

test('the ring buffer holds a window plus the slack the demodulation needs', function () {
  assert.match(INO, /const int RING_N = 2 \* N;/);
  var every = inoInt('UPDATE_EVERY'), ringN = 2 * N;
  assert.ok(every > 0 && every <= N, 'windows should overlap or touch');
  // the demodulation takes about 12 ms (300 samples); the slack is far larger
  assert.ok(ringN - N >= 1000, 'slack before the oldest sample is overwritten');
  assert.equal(FS / every, 20, 'update rate (Hz) the README states');
});

// the table as initDemod() builds it: first half rounded, second half negated
function makeTables() {
  var s = new Int16Array(LUT_N), c = new Int16Array(LUT_N), half = LUT_N / 2;
  for (var i = 0; i < half; i++) {
    var a = 2 * Math.PI * i / LUT_N;
    s[i] = Math.round(LUT_SCALE * Math.sin(a)); c[i] = Math.round(LUT_SCALE * Math.cos(a));
    s[i + half] = -s[i]; c[i + half] = -c[i];
  }
  return { s: s, c: c };
}
// one LED, one photodiode: the loop of robot.ino with integers
function demodTable(x, f, tab) {
  var accS = 0, accC = 0, idx = 0, step = Math.round(f / F_STEP) % LUT_N;
  for (var i = 0; i < N; i++) {
    accS += x[i] * tab.s[idx]; accC += x[i] * tab.c[idx];
    idx += step; if (idx >= LUT_N) idx -= LUT_N;
  }
  return Math.sqrt(accS * accS + accC * accC) / (N * LUT_SCALE);
}
// the loop it replaces: sin / cos per sample in single precision
function demodOld(x, f) {
  var fr = Math.fround, cs = fr(0), cc = fr(0);
  for (var i = 0; i < N; i++) {
    var angle = fr(2 * Math.PI * f * i / FS);
    cs = fr(cs + fr(x[i] * fr(Math.sin(angle)))); cc = fr(cc + fr(x[i] * fr(Math.cos(angle))));
  }
  return fr(fr(1 / N) * Math.sqrt(fr(fr(cs * cs) + fr(cc * cc))));
}
function demodExact(x, f) {
  var s = 0, c = 0;
  for (var i = 0; i < N; i++) { var a = 2 * Math.PI * f * i / FS; s += x[i] * Math.sin(a); c += x[i] * Math.cos(a); }
  return Math.sqrt(s * s + c * c) / N;
}

test('table demodulation gives the RSS of the per-sample sin / cos loop', function () {
  var r = rng(42), tab = makeTables(), lit = [3700, 4100, 1300, 1700];
  [200, 500, 800].forEach(function (dc) {
    var amp = lit.map(function () { return 0.2 + 2 * r(); }), ph = lit.map(function () { return 2 * Math.PI * r(); });
    var x = new Int32Array(N);
    for (var i = 0; i < N; i++) {
      var v = dc + 3 * (r() + r() + r() - 1.5); // ADC noise of a few counts
      lit.forEach(function (f, k) { v += amp[k] * Math.sin(2 * Math.PI * f * i / FS + ph[k]); });
      x[i] = Math.max(0, Math.min(1023, Math.round(v)));
    }
    FREF.forEach(function (f) { // lit and unlit frequencies
      var exact = demodExact(x, f), tb = demodTable(x, f, tab), old = demodOld(x, f);
      assert.ok(Math.abs(tb - exact) < 1e-4, 'table vs exact at ' + f + ' Hz, dc ' + dc + ': ' + tb + ' vs ' + exact);
      assert.ok(Math.abs(old - exact) < 5e-3, 'old vs exact at ' + f + ' Hz, dc ' + dc + ': ' + old + ' vs ' + exact);
    });
  });
});

// ---- EKF update --------------------------------------------------------------
function zeros(r, c) { var m = []; for (var i = 0; i < r; i++) { m.push([]); for (var j = 0; j < c; j++) m[i].push(0); } return m; }
function mul(A, B) {
  var out = zeros(A.length, B[0].length);
  for (var i = 0; i < A.length; i++) for (var j = 0; j < B[0].length; j++) for (var k = 0; k < B.length; k++) out[i][j] += A[i][k] * B[k][j];
  return out;
}
function tr(A) { return A[0].map(function (_, j) { return A.map(function (r) { return r[j]; }); }); }
function inv(A) {
  var n = A.length, M = A.map(function (r, i) { return r.concat(r.map(function (_, j) { return i === j ? 1 : 0; })); });
  for (var c = 0; c < n; c++) {
    var p = c;
    for (var r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
    var t = M[c]; M[c] = M[p]; M[p] = t;
    var d = M[c][c];
    for (var k = 0; k < 2 * n; k++) M[c][k] /= d;
    for (r = 0; r < n; r++) if (r !== c) { var f = M[r][c]; for (k = 0; k < 2 * n; k++) M[r][k] -= f * M[c][k]; }
  }
  return M.map(function (r) { return r.slice(n); });
}

var NS = 8, NZ = 27, SIGMA2 = 0.01;
// the update robot.ino did before: K = P J' (R + J P J')^-1 over all 27 values
// (rows of LEDs that are off are 0 and their innovation is 0), Joseph form
function updateBatch(xp, Pp, J, zn, zh) {
  var R = zeros(NZ, NZ), I = zeros(NS, NS), i;
  for (i = 0; i < NZ; i++) R[i][i] = SIGMA2;
  for (i = 0; i < NS; i++) I[i][i] = 1;
  var S = mul(mul(J, Pp), tr(J));
  for (i = 0; i < NZ; i++) S[i][i] += SIGMA2;
  var K = mul(mul(Pp, tr(J)), inv(S));
  var x = xp.slice();
  for (var a = 0; a < NS; a++) for (i = 0; i < NZ; i++) x[a] += K[a][i] * (zn[i] - zh[i]);
  var KJ = mul(K, J), IKJ = I.map(function (r, a) { return r.map(function (v, b) { return v - KJ[a][b]; }); });
  var P = mul(mul(IKJ, Pp), tr(IKJ)), KRK = mul(mul(K, R), tr(K));
  for (a = 0; a < NS; a++) for (var b = 0; b < NS; b++) P[a][b] += KRK[a][b];
  return { x: x, P: P };
}
// ekfUpdateSequential() of robot.ino, loop for loop
function updateSequential(xp, Pp, J, zn, zh, ledOn) {
  var x = xp.slice(), P = Pp.map(function (r) { return r.slice(); });
  var h = [], Ph = [], hP = [], K = [], Mh = [], M = zeros(NS, NS), a, b, s;
  for (var f = 0; f < 9; f++) {
    if (!ledOn[f]) continue;
    for (var g = 0; g < 3; g++) {
      var i = 3 * f + g, S = SIGMA2, innov = zn[i] - zh[i];
      for (a = 0; a < NS; a++) h[a] = J[i][a];
      for (a = 0; a < NS; a++) {
        s = 0; for (b = 0; b < NS; b++) s += P[a][b] * h[b];
        Ph[a] = s;
        s = 0; for (b = 0; b < NS; b++) s += h[b] * P[b][a];
        hP[a] = s;
      }
      for (a = 0; a < NS; a++) { S += h[a] * Ph[a]; innov -= h[a] * (x[a] - xp[a]); }
      for (a = 0; a < NS; a++) { K[a] = Ph[a] / S; x[a] += K[a] * innov; }
      for (a = 0; a < NS; a++) for (b = 0; b < NS; b++) M[a][b] = P[a][b] - K[a] * hP[b];
      for (a = 0; a < NS; a++) { s = 0; for (b = 0; b < NS; b++) s += M[a][b] * h[b]; Mh[a] = s; }
      for (a = 0; a < NS; a++) for (b = 0; b < NS; b++) P[a][b] = M[a][b] - Mh[a] * K[b] + SIGMA2 * K[a] * K[b];
    }
  }
  return { x: x, P: P };
}

test('EKF update one value at a time equals the 27 x 27 update', function () {
  var r = rng(9), IX = 0, IY = 2, ITH = 4, IZ = 6, eps = 0.01;
  [[1, 2, 7, 8], [1, 2, 7, 8, 0, 3, 6], [7]].forEach(function (lit) {
    var ledOn = C.ROW_LED.map(function (led) { return lit.indexOf(led) >= 0; });
    for (var trial = 0; trial < 20; trial++) {
      // predicted state and a random symmetric positive definite covariance
      var xp = [-0.5 + r() * 0.6, 0.1 * (r() - 0.5), -0.5 + r(), 0.1 * (r() - 0.5), 6 * (r() - 0.5), 0.2 * (r() - 0.5), 0.3 * r(), 0.1 * (r() - 0.5)];
      var G = zeros(NS, NS), a, b;
      for (a = 0; a < NS; a++) for (b = 0; b < NS; b++) G[a][b] = 0.1 * (r() - 0.5);
      var Pp = mul(G, tr(G));
      for (a = 0; a < NS; a++) Pp[a][a] += 1e-3;
      // Jacobian by central differences and the prediction, as in robot.ino
      var J = zeros(NZ, NS), zh = [], zn = [];
      function rssAt(q, row, l) { return C.predictRss(row, l, q[IX], q[IY], q[IZ], q[ITH]); }
      for (var row = 0; row < 9; row++) for (var l = 0; l < 3; l++) {
        var i = 3 * row + l;
        zn[i] = ledOn[row] ? rssAt(xp, row, l) + 0.1 * (r() - 0.5) : 0;
        zh[i] = ledOn[row] ? rssAt(xp, row, l) : zn[i];
        if (!ledOn[row]) continue;
        [IX, IY, ITH, IZ].forEach(function (j) {
          var qp = xp.slice(), qm = xp.slice();
          qp[j] += eps; qm[j] -= eps;
          J[i][j] = (rssAt(qp, row, l) - rssAt(qm, row, l)) / (2 * eps);
        });
      }
      var A = updateBatch(xp, Pp, J, zn, zh), B = updateSequential(xp, Pp, J, zn, zh, ledOn);
      for (a = 0; a < NS; a++) {
        assert.ok(Math.abs(A.x[a] - B.x[a]) < 1e-9, 'x[' + a + '] ' + A.x[a] + ' vs ' + B.x[a]);
        for (b = 0; b < NS; b++) assert.ok(Math.abs(A.P[a][b] - B.P[a][b]) < 1e-9, 'P[' + a + '][' + b + ']');
      }
    }
  });
});

test('robot.ino keeps the model of calib-model.js in the faster EKF code', function () {
  // both updates and the Jacobian go through the same prediction
  assert.match(INO, /const bool EKF_SEQUENTIAL = (true|false);/);
  assert.match(INO, /Q\(i, i\) = Q0\[i\] \* T \/ T_REF;/);
});

// The wait for the next window, written as in loop(): sampleCount (uint32)
// and ringWrite advance together in the timer; the loop waits for
// UPDATE_EVERY new samples and takes the N samples before ringWrite.
test('window wait and start stay right when sampleCount wraps at 2^32 (after 47.7 h)', function () {
  assert.match(INO, /ready = firstWindow \? end >= \(uint32_t\)N : \(uint32_t\)\(end - lastEnd\) >= \(uint32_t\)UPDATE_EVERY;/);
  assert.match(INO, /noInterrupts\(\);\s*end = sampleCount;\s*w = ringWrite;\s*interrupts\(\);/);
  assert.match(INO, /const int winStart = \(w >= N\) \? w - N : w - N \+ RING_N;/);
  var RING_N = 2 * N, UPDATE_EVERY = inoInt('UPDATE_EVERY');
  // start 3 windows before the wrap; ringWrite is the slot count mod RING_N
  // since power-up, which is not sampleCount % RING_N once sampleCount wraps
  var slots = 4294967296 - 3 * UPDATE_EVERY - 7;           // samples since power-up
  var count = slots >>> 0, ringW = slots % RING_N, lastEnd = count, windows = 0;
  for (var step = 0; step < 10 * UPDATE_EVERY; step++) {
    count = (count + 1) >>> 0; ringW = (ringW + 1) % RING_N;  // one timer tick
    var ready = ((count - lastEnd) >>> 0) >= UPDATE_EVERY;
    if (!ready) continue;
    windows++;
    lastEnd = count;
    var winStart = ringW >= N ? ringW - N : ringW - N + RING_N;
    assert.equal(winStart, ((slots + step + 1 - N) % RING_N + RING_N) % RING_N, 'window start after ' + windows + ' windows');
  }
  assert.equal(windows, 10, 'one window every UPDATE_EVERY samples, also across the wrap');
});

test('robot.ino: MODE <1|2|3> switches the output and is answered with "# MODE <n>"', function () {
  assert.match(INO, /if \(sscanf\(buf, "MODE %d", &num\) == 1\) \{\s*if \(num >= 1 && num <= 3\) mode = num;\s*out\.print\("# MODE "\); out\.println\(mode\);/);
  assert.match(INO, /int mode = 2;/);
  var page = fs.readFileSync(path.join(__dirname, '..', 'web', 'js', 'calib-page.js'), 'utf8');
  assert.equal(page.split("send('MODE 3\\n');").length - 1, 1, 'calibrate page sends MODE 3 on serial connect');
});

/* ---------- IMU tilt (task #5, 2026-11-26) ---------- */
// The C++ lines of robot.ino, turned into JS (only arithmetic, cosf / sinf /
// atan2f / sqrtf and array reads), so the test checks the firmware's own text.
function cToJs(src) {
  return src.replace(/\bconst float\b|\bfloat\b|\bint\b/g, 'var')
    .replace(/\b(cosf|sinf|atan2f|sqrtf)\(/g, function (m, f) { return 'Math.' + f.slice(0, -1) + '('; })
    .replace(/\bv\(l, (\d)\)/g, 'v[l][$1]');
}
function inoBlock(startRe) {
  var i = INO.search(startRe);
  assert.ok(i >= 0, startRe + ' not found in robot.ino');
  var open = INO.indexOf('{', i), depth = 0;
  for (var j = open; j < INO.length; j++) {
    if (INO[j] === '{') depth++;
    if (INO[j] === '}' && --depth === 0) return INO.slice(open + 1, j);
  }
  throw new Error('unbalanced braces');
}
var D = Math.PI / 180;
var V = C.ALPHA.map(function (a) { return [Math.cos(C.BETA) * Math.cos(a), -Math.cos(C.BETA) * Math.sin(a), Math.sin(C.BETA)]; });

test('robot.ino setTilt() turns the photodiode normals exactly as pdNormal() in calib-model.js', function () {
  var body = cToJs(inoBlock(/void setTilt\(float pitch, float roll\)/)).replace(/tiltPitch = pitch; tiltRoll = roll;/, '');
  var setTilt = new Function('pitch', 'roll', 'v', 'VT', 'var N_PD = 3;' + body); // eslint-disable-line no-new-func
  [[0, 0], [5, 0], [0, -5], [10, 7], [-20, 15]].forEach(function (pr) {
    var VT = [[], [], []];
    setTilt(pr[0] * D, pr[1] * D, V, VT);
    for (var l = 0; l < 3; l++) {
      var want = C.pdNormal(l, 0, pr[0] * D, pr[1] * D);
      for (var i = 0; i < 3; i++) assert.ok(Math.abs(VT[l][i] - want[i]) < 1e-12, 'PD ' + l + ' tilt ' + pr);
    }
  });
});

test('robot.ino reads pitch / roll from the accelerometer and gyro with the page\'s signs', function () {
  var src = INO.slice(INO.indexOf('const float pAcc'), INO.indexOf('const unsigned long now'));
  var acc = new Function('a', cToJs(src) + 'return [pAcc, rAcc];'); // eslint-disable-line no-new-func
  [[5, 0], [0, 5], [10, -7], [-20, 15], [3, 24]].forEach(function (pr) {
    // at rest the accelerometer reads "up" in the robot's frame: the world z
    // axis seen from a robot turned as pdNormal() turns it
    var up = [0, 1, 2].map(function (i) {
      var e = [0, 0, 0]; e[i] = 1;
      var cp = Math.cos(pr[0] * D), sp = Math.sin(pr[0] * D), cr = Math.cos(pr[1] * D), sr = Math.sin(pr[1] * D);
      var r2 = sr * e[1] + cr * e[2];
      return sp * e[0] + cp * r2;   // z of the turned axis
    });
    var got = acc(up);
    assert.ok(Math.abs(got[0] / D - pr[0]) < 1e-9 && Math.abs(got[1] / D - pr[1]) < 1e-9, 'tilt ' + pr + ' -> ' + got.map(function (x) { return x / D; }));
  });
  // gyro: lifting the front turns the robot about its -left axis (g[1] < 0),
  // so pitch must grow when g[1] is negative; roll grows with g[0]
  assert.match(INO, /imuPitch = k \* \(imuPitch - g\[1\] \* dt\) \+ \(1 - k\) \* pAcc;/);
  assert.match(INO, /imuRoll = k \* \(imuRoll \+ g\[0\] \* dt\) \+ \(1 - k\) \* rAcc;/);
});

test('robot.ino: IMU on GP4 / GP5, model tilt only from the IMU, pitch / roll as values 5 and 6', function () {
  assert.match(INO, /Wire\.setSDA\(4\);/);
  assert.match(INO, /Wire\.setSCL\(5\);/);
  assert.match(INO, /const uint8_t IMU_ADDR = 0x68;/);
  assert.match(INO, /if \(imuOk && imuInEkf && imuZeroed\) setTilt\(imuPitch - imuZeroP, imuRoll - imuZeroR\);/);
  assert.match(INO, /const float w0 = c0 \* VT\[l\]\[0\] \+ s0 \* VT\[l\]\[1\];/);
  ['IMU ZERO', 'IMU %d', '"IMU"'].forEach(function (c) { assert.ok(INO.indexOf(c) >= 0, c); });
  // no IMU: the line stays x, y, angle, z as before
  assert.match(INO, /if \(imuOk\) \{\s*out\.print\(zcm\); out\.print\(", "\);/);
});

test('robot.ino: the IMU tilt reaches the EKF only after IMU 1 and an IMU ZERO since power-up (code review 2026-12-04)', function () {
  assert.match(INO, /^bool imuInEkf = false; /m);
  assert.match(INO, /^bool imuZeroed = false; /m);
  // set only where a zero finishes, never anywhere else
  assert.equal(INO.split('imuZeroed = true;').length - 1, 1);
  assert.match(INO, /imuZeroP = imuZeroSumP \/ 20; imuZeroR = imuZeroSumR \/ 20;\s*imuZeroed = true;/);
  assert.equal(INO.split('setTilt(imuPitch').length - 1, 1, 'one place puts the IMU tilt into the model');
});

test('robot.ino: IMU ZERO is answered even when the IMU drops out (code review 2026-12-04)', function () {
  assert.match(INO, /if \(\+\+imuFails >= 20\) \{[^}]*imuOk = false;\s*out\.println\("# IMU lost"\);\s*if \(imuZeroLeft > 0\) \{ imuZeroLeft = 0; out\.println\("# IMU ZERO failed"\); \}/);
});

test('robot.ino: only a known WHO_AM_I is taken as an IMU (code review 2026-12-04)', function () {
  var m = /const bool known = ([^;]+);/.exec(INO);
  assert.ok(m, 'known WHO_AM_I list');
  var ids = m[1].match(/0x[0-9A-Fa-f]+/g).map(function (h) { return parseInt(h, 16); }).sort(function (a, b) { return a - b; });
  assert.deepEqual(ids, [0x68, 0x70, 0x71, 0x72, 0x98]);
  assert.match(INO, /if \(who >= 0 && !known\) \{\s*imuOk = false;\s*out\.print\("# IMU unknown who=0x"\);/);
  assert.match(INO, /imuOk = known\s*&& imuWrite\(0x6B, 0x01\)/);
});
