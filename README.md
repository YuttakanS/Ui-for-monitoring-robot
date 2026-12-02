LED positioning robot

A robot finds its own position from 9 blinking LEDs above it. Three photodiodes on
the robot measure the light, the Pico W firmware separates each LED by its
frequency and estimates x, y, heading and height with an EKF, and the web pages show
the result over USB serial. (WiFi is off on this branch: `USE_WIFI 0` in the
firmware and no WiFi button on the pages; the WiFi pages are on `main`.)

## Layout

```
web/                    the web pages (open the .html files in Chrome or Edge)
  index.html            Position Monitor: map, 3D view, time graph, CSV recording
  calibrate.html        Calibrate PtxGamma, PD_GAIN and RSS_OFFSET at known poses
  style.css
  js/
    monitor.js          Position Monitor page (serial, map, 3D, CSV)
    calib-model.js      the firmware's light model in JavaScript, and the fitting
                        (also used by the tests)
    calib-page.js       Calibrate page
  models/               3D models for the 3D view (generated, see tools/models-src)
  vendor/               three.js
firmware/
  robot/robot.ino       firmware (Arduino IDE, board "Raspberry Pi Pico" or "Pico W")
  robot/README.md       firmware notes, calibration and board test results
data/
  2026-11-19/           calibration, position check and motion recordings
docs/
  firmware-explained.md how the firmware works and how it changed (Thai)
tools/
  models-src/           build_models.js (npm run models) makes web/models
tests/                  npm test (Node, no dependencies)
```

## Use

- **Web pages:** open `web/index.html` (or `web/calibrate.html`) in Chrome or Edge.
  Connect over USB (Web Serial).
- **Firmware:** open `firmware/robot/robot.ino` in Arduino IDE and upload
  (`wifi_secrets.h` is only needed with `USE_WIFI 1`).
- **Without the board:** press Demo on the page.
- **Tests:** `npm test`.

The constants of the light model in `web/js/calib-model.js` must match
`firmware/robot/robot.ino`; the tests check this.
