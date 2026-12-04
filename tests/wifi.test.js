// Tests for the WiFi part of robot.ino (task #3), read as text. WiFi is off
// on this branch (USE_WIFI 0, 2026-12-02: USB serial only, no WiFi on the
// pages); the code stays in the .ino so USE_WIFI 1 still builds.
// Run: npm test
'use strict';
var test = require('node:test');
var assert = require('node:assert/strict');
var fs = require('node:fs');
var path = require('node:path');
var cp = require('node:child_process');

var ROOT = path.join(__dirname, '..');
var INO = fs.readFileSync(path.join(ROOT, 'firmware', 'robot', 'robot.ino'), 'utf8');

test('WiFi is off: robot.ino has USE_WIFI 0 and the pages have no WiFi', function () {
  assert.match(INO, /^#define USE_WIFI 0$/m);
  ['index.html', 'calibrate.html', 'tilt-test.html'].forEach(function (p) {
    var html = fs.readFileSync(path.join(ROOT, 'web', p), 'utf8');
    assert.doesNotMatch(html, /btnWifi|wifiHost|wifi-link.js/i, p);
  });
  ['monitor.js', 'calib-page.js', 'tilt-page.js'].forEach(function (p) {
    var js = fs.readFileSync(path.join(ROOT, 'web', 'js', p), 'utf8');
    assert.doesNotMatch(js, /RAWifi|'wifi'/, p);
  });
});

/* ---------- robot.ino (text) ---------- */

test('robot.ino WiFi code (for USE_WIFI 1): endpoints, framing, address and CORS', function () {
  assert.match(INO, /#include "wifi_secrets\.h"/);
  assert.match(INO, /const IPAddress WIFI_IP\(192, 168, 42, 1\);/);
  assert.match(INO, /strncmp\(r, "GET \/events", 11\)/);
  assert.match(INO, /strncmp\(r, "GET \/cmd\?", 9\)/);
  assert.match(INO, /ringPut\("data: ", 6\);[\s\S]*?ringPut\("\\n\\n", 2\);/);
  assert.match(INO, /Access-Control-Allow-Origin: \*\\r\\nAccess-Control-Allow-Private-Network: true/);
  assert.match(INO, /Content-Type: text\/event-stream/);
  // every output line goes through `out` (USB serial + WiFi), none straight to Serial
  var code = INO.replace(/\/\/.*$/gm, '');
  assert.deepEqual(code.match(/Serial\.print/g), null);
  assert.match(code, /void handleCommand\(const char\* buf\)/);
  // WiFi is served while loop() waits for the next window (core 0 only)
  assert.match(code, /if \(!ready\) wifiPoll\(\);/);
  assert.doesNotMatch(code, /void (setup1|loop1)\(/);
});

test('WiFi password stays out of git: wifi_secrets.h is ignored, only the example is tracked', function () {
  var secrets = 'firmware/robot/wifi_secrets.h';
  var ignored = cp.spawnSync('git', ['check-ignore', '-q', secrets], { cwd: ROOT });
  assert.equal(ignored.status, 0, secrets + ' must be in .gitignore');
  var tracked = cp.spawnSync('git', ['ls-files', '--error-unmatch', secrets], { cwd: ROOT });
  assert.notEqual(tracked.status, 0, secrets + ' must not be tracked');
  var ex = fs.readFileSync(path.join(ROOT, 'firmware', 'robot', 'wifi_secrets.example.h'), 'utf8');
  var pass = /#define WIFI_AP_PASS "([^"]*)"/.exec(ex);
  assert.ok(pass && pass[1].length >= 8 && pass[1].length <= 63, 'example password: 8-63 characters');
  assert.match(ex, /#define WIFI_AP_SSID "[^"]+"/);
});
