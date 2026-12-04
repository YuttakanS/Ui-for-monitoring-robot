/* How far does the light model carry towards a drone? A check on the PC
 * (2026-12-02), before any firmware is changed.
 *
 *   node tools/eval-drone.js
 *
 * The robot has only been measured level on the floor. A drone tilts further
 * and flies higher, so this asks, with the firmware's constants and the 7
 * level floor poses of 2026-11-25 / 26:
 *   A. Tilt 0-40 deg: x / y when the model is level (firmware without an IMU),
 *      when the tilt is known (IMU), and when the IMU is 2 deg off.
 *   B. Height 0-60 cm: x / y and z, level and tilted 10 deg (tilt known).
 *   C. How much of the light is left: values out of a photodiode's field of
 *      view, and how strongly z shows in the RSS.
 *   D. z when the lamps are 5 % brighter or dimmer than calibrated.
 *
 * RSS for a pose that was never measured = the model there x the misfit the
 * real robot showed at the same x, y on the floor (measured / model, per
 * value), as tools/eval-tilt.js part B. This ASSUMES the misfit stays the
 * same when the robot tilts or rises, which nobody has measured: the numbers
 * are a lower bound on the error, not a prediction.
 * Solved with solvePose() (x, y, yaw, z from one RSS line: where the EKF
 * settles for a robot that holds still), the 6 brightest LEDs as LED_USE_K.
 */
'use strict';
var fs = require('fs');
var path = require('path');
var C = require(path.join(__dirname, '..', 'web', 'js', 'calib-model.js'));

var ROOT = path.join(__dirname, '..', 'data');
function read(f) { return C.csvToPoses(fs.readFileSync(path.join(ROOT, f), 'utf8')).poses; }
// the same 7 poses as the solveTilt test in tests/calibrate.test.js
var poses = read('2026-11-25/calib_105643.csv')
  .filter(function (p) { return !(p.z > 0) && !(p.x === -25 && p.y === -25); })
  .concat(read('2026-11-26/floor_x0_y45.csv'));
var D = Math.PI / 180, NV = C.N_LED * C.N_PD;

function sorted(a) { return a.slice().sort(function (x, y) { return x - y; }); }
function quant(a, q) { var s = sorted(a), i = (s.length - 1) * q, lo = Math.floor(i), hi = Math.ceil(i); return s[lo] + (s[hi] - s[lo]) * (i - lo); }
function med(a) { return quant(a, 0.5); }
function p95(a) { return quant(a, 0.95); }
function mean(a) { return a.reduce(function (s, v) { return s + v; }, 0) / a.length; }
function f(v, n) { return v.toFixed(n === undefined ? 1 : n); }
function pad(s, n) { s = String(s); while (s.length < n) s = ' ' + s; return s; }

// model RSS (firmware constants) at pose p (cm, deg) with overrides in s
function model(p, s) {
  s = s || {};
  var out = [], z = (s.z !== undefined ? s.z : (p.z || 0)) / 100;
  var o = { pitch: (s.pitch || 0) * D, roll: (s.roll || 0) * D };
  if (s.gamma) o.gamma = s.gamma;
  for (var row = 0; row < C.N_LED; row++) for (var l = 0; l < C.N_PD; l++)
    out.push(C.predictRss(row, l, p.x / 100, p.y / 100, z, (p.theta || 0) * D, o));
  return out;
}
// what the real robot read against the model, per value, level on the floor
var ratios = poses.map(function (p) { var m = model(p); return p.rss.map(function (v, i) { return v / m[i]; }); });
function synth(i, s) { var m = model(poses[i], s), r = ratios[i]; return m.map(function (v, j) { return v * r[j]; }); }

// tilt the solver believes (deg); null = level model
function solve(rss, believed) {
  var o = {};
  if (believed) { o.pitch = believed.pitch * D; o.roll = believed.roll * D; }
  return C.solvePose(C.selectLeds(rss), o);
}
function xyErr(s, p) { return Math.hypot(s.x - p.x, s.y - p.y); }
function yawErr(s, p) { var d = s.theta - (p.theta || 0); return Math.abs(Math.atan2(Math.sin(d * D), Math.cos(d * D)) / D); }

// 8 directions of a tilt of t degrees
var DIRS = [0, 45, 90, 135, 180, 225, 270, 315];
function tilts(t) {
  if (t === 0) return [{ pitch: 0, roll: 0 }];
  return DIRS.map(function (a) { return { pitch: t * Math.cos(a * D), roll: t * Math.sin(a * D) }; });
}
var IMU_ERR = [[2, 0], [-2, 0], [0, 2], [0, -2]];

console.log('Light model towards a drone: ' + poses.length + ' level floor poses, firmware constants, ' + C.LED_USE_K + ' brightest LEDs');
console.log('Misfit of the real robot (level, floor) carried over to the tilted / raised pose: an assumption, see the header.\n');

// ---- A. tilt ----------------------------------------------------------------------
console.log('A. Tilt at z = 0, every pose x 8 tilt directions. x / y error in cm: median / P95');
console.log('   tilt   level model      tilt known     IMU 2 deg off   yaw err (known)   z err (known)');
[0, 5, 10, 15, 20, 25, 30, 40].forEach(function (t) {
  var eLevel = [], eKnown = [], eOff = [], yaw = [], zz = [];
  poses.forEach(function (p, i) {
    tilts(t).forEach(function (tl) {
      var rss = synth(i, tl);
      eLevel.push(xyErr(solve(rss, null), p));
      var k = solve(rss, tl);
      eKnown.push(xyErr(k, p)); yaw.push(yawErr(k, p)); zz.push(Math.abs(k.z - (p.z || 0)));
      IMU_ERR.forEach(function (e) { eOff.push(xyErr(solve(rss, { pitch: tl.pitch + e[0], roll: tl.roll + e[1] }), p)); });
    });
  });
  console.log(pad(t + ' deg', 9) + pad(f(med(eLevel)) + ' / ' + f(p95(eLevel)), 14) + pad(f(med(eKnown)) + ' / ' + f(p95(eKnown)), 16) +
    pad(f(med(eOff)) + ' / ' + f(p95(eOff)), 18) + pad(f(med(yaw)) + ' deg', 16) + pad(f(med(zz)) + ' cm', 16));
});

// ---- B. height --------------------------------------------------------------------
console.log('\nB. Height (LEDs are 92 cm above the photodiodes on the floor; the firmware keeps z in 0-' + f(C.Z_MAX * 100, 0) + ' cm)');
console.log('   error in cm: median / P95 (x / y) and median / max (z)');
console.log('      z     level: x/y         z     tilted 10 deg, known: x/y         z');
[0, 10, 20, 30, 40, 50, 60].forEach(function (z) {
  var a = [], az = [], b = [], bz = [];
  poses.forEach(function (p, i) {
    var s = solve(synth(i, { z: z }), null);
    a.push(xyErr(s, p)); az.push(Math.abs(s.z - z));
    tilts(10).forEach(function (tl) {
      var k = solve(synth(i, { z: z, pitch: tl.pitch, roll: tl.roll }), tl);
      b.push(xyErr(k, p)); bz.push(Math.abs(k.z - z));
    });
  });
  console.log(pad(z + ' cm', 9) + pad(f(med(a)) + ' / ' + f(p95(a)), 14) + pad(f(med(az)) + ' / ' + f(Math.max.apply(null, az)), 14) +
    pad(f(med(b)) + ' / ' + f(p95(b)), 22) + pad(f(med(bz)) + ' / ' + f(Math.max.apply(null, bz)), 14));
});

// ---- C. light left -----------------------------------------------------------------
// pure model, on a grid over the frame, every yaw: no measured data involved
var GRID = [];
[-50, -25, 0, 25, 50].forEach(function (x) { [-50, -25, 0, 25, 50].forEach(function (y) { [0, 60, 120, 180, 240, 300].forEach(function (th) { GRID.push({ x: x, y: y, theta: th }); }); }); });
function lightStats(s) {
  var dark = [], seen = [], sens = [];
  GRID.forEach(function (g) {
    tilts(s.tilt || 0).forEach(function (tl) {
      var st = { z: s.z || 0, pitch: tl.pitch, roll: tl.roll };
      var m = model(g, st), up = model(g, { z: st.z + 1, pitch: tl.pitch, roll: tl.roll });
      var nDark = 0, nSeen = 0, num = 0, den = 0;
      for (var row = 0; row < C.N_LED; row++) {
        var n = 0;
        for (var l = 0; l < C.N_PD; l++) {
          var v = m[row * C.N_PD + l] - C.RSS_OFFSET;
          if (v <= 0) nDark++; else n++;
          num += Math.abs(up[row * C.N_PD + l] - m[row * C.N_PD + l]); den += m[row * C.N_PD + l];
        }
        if (n === C.N_PD) nSeen++;
      }
      dark.push(nDark); seen.push(nSeen); sens.push(100 * num / den);
    });
  });
  return { dark: mean(dark), darkMax: Math.max.apply(null, dark), seen: mean(seen), seenMin: Math.min.apply(null, seen), sens: mean(sens) };
}
console.log('\nC. Light left (model only; 25 places x 6 headings x 8 tilt directions)');
console.log('   "dark" = values of the ' + NV + ' with the LED outside the photodiode\'s field of view;');
console.log('   "seen by 3" = LEDs all three photodiodes see (of ' + C.N_LED + ')');
console.log('     z   tilt     dark mean / max   seen by 3 mean / min   RSS change per cm of z');
[[0, 0], [0, 10], [0, 20], [0, 30], [0, 40], [30, 0], [30, 20], [30, 30], [50, 0], [50, 20], [50, 30]].forEach(function (c) {
  var s = lightStats({ z: c[0], tilt: c[1] });
  console.log(pad(c[0], 6) + pad(c[1], 7) + pad(f(s.dark) + ' / ' + s.darkMax, 20) + pad(f(s.seen) + ' / ' + s.seenMin, 23) + pad(f(s.sens, 2) + ' %', 22));
});

// ---- D. lamp brightness -------------------------------------------------------------
console.log('\nD. z when every LED is brighter / dimmer than calibrated (level). z solved - true z in cm, median over the poses;');
console.log('   "as calibrated" is the bias the misfit alone gives. z = 0 is left out: the firmware keeps z >= 0, which hides a negative error.');
console.log('      z   as calibrated    -5 %    +5 %   +10 %     x / y median at +5 % (cm)');
[20, 40].forEach(function (z) {
  var line = pad(z + ' cm', 9), xy = [];
  [1, 0.95, 1.05, 1.10].forEach(function (g) {
    var dz = [];
    poses.forEach(function (p, i) {
      var bright = model(p, { z: z, gamma: C.CURRENT_GAMMA.map(function (v) { return v * g; }) });
      var s = solve(bright.map(function (v, j) { return v * ratios[i][j]; }), null);
      dz.push(s.z - z); if (g === 1.05) xy.push(xyErr(s, p));
    });
    line += pad(f(med(dz)), g === 1 ? 16 : 8);
  });
  console.log(line + pad(f(med(xy)), 14));
});
