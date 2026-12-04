# ผลตรวจหา bug (2026-12-02, branch `feature/task-5-imu`, commit `6254775`)

ตรวจด้วย subagent 4 ตัว (firmware · หน้า Position Monitor · calibration/tilt · WiFi/เครื่องมือ/ความตรงกันข้ามไฟล์) อ่านอย่างเดียว
`npm test` ผ่าน 101 ตัว ณ ตอนตรวจ
**2026-12-02 แก้แล้ว: ข้อ 1a, 1b, 1c, 3, 4, 6, 7** (test เพิ่มเป็น 104 ตัว ผ่านทั้งหมด · หน้าเว็บยังไม่ได้เปิดในเบราว์เซอร์) · ข้อ 2, 5 (firmware) ยังไม่ได้แก้
- 1a/1b `tilt-page.js`: จุด Demo แทนได้แค่จุด Demo · export ทั้งสองปุ่มปิดเมื่อมีจุด Demo อยู่ (รวมที่ซ่อนด้วย "เฉพาะจุดบนพื้น") และ export ข้อมูลดิบกรองจุด Demo ออก
- 1c `calib-page.js`: จุด Demo มี `demo: true` ไม่ถูกจำ ไม่แทนจุดจริง หายเมื่อหยุด Demo · ระหว่างมีจุด Demo ตาราง fit ใช้เฉพาะจุด Demo (จุดจริงไม่ปน) ปุ่ม Export และ Copy บรรทัด firmware ปิด และบรรทัด firmware มีหมายเหตุว่าเป็นข้อมูลจำลอง
- 3 `clearLog()` รีเซ็ต `recSlot`
- 4 `wifi-link.js`: คำสั่งละไม่เกิน `CMD_TIMEOUT` 3 s (`AbortController`) · `close()` ยกเลิกคำสั่งที่ค้างและทิ้งคิว · `send()` หลัง `close()` ไม่ส่ง
- 6 `solvePose` rms หารด้วย `nVal`
- 7 `rssToAverage()` ใน `monitor.js` (export ไว้ test): เฉลี่ยเฉพาะรอบที่ LED ที่อ่านได้ชุดเดียวกับรอบล่าสุด, ห่างไม่เกิน `RSS_MAX_AGE` 1 s, และ x, y, **z** ห่างไม่เกิน 1.5 cm / yaw 3°

สถานะ: `ยืนยัน` = เปิดโค้ดดูแล้วตรงตามที่รายงาน · `อ่านโค้ด` = ยังไม่ได้ทดสอบจริง ต้องลองบนบอร์ด/เบราว์เซอร์

## ควรแก้ (เรียงตามความรุนแรง)

| # | ไฟล์ | ปัญหา | สถานะ | ต้องใช้บอร์ด |
|---|---|---|---|---|
| 1a | `web/js/tilt-page.js:208` (`addPoint`) | บันทึกจุดในโหมด Demo ที่ตำแหน่งเดียวกับจุดจริง → เขียนทับจุดจริง หยุด Demo แล้วจุดหายจากหน้าเว็บและ `ra.tilt.points` | ยืนยัน | ไม่ |
| 1b | `web/js/tilt-page.js:243` กับ `:372` | ปุ่ม export ดูแค่จุดที่มองเห็น แต่ export ทุกจุด: ติ๊ก "ใช้เฉพาะจุดบนพื้น" ขณะมีจุด Demo ที่ z = 3 → จุดจำลองหลุดไปใน CSV | ยืนยัน | ไม่ |
| 1c | `web/js/calib-page.js:288` | หน้า calibrate ไม่กันข้อมูล Demo เลย: ถูกจำใน `ra.calib.poses` ทับจุดจริง เข้า `fitModel` และ export ได้ | ยืนยัน | ไม่ |
| 2 | `firmware/robot/robot.ino:558` | IMU อ่านไม่ได้ 20 ครั้ง → `imuOk = false` ไม่มีที่ไหนตั้งกลับนอกจาก `imuBegin()` ตอนเปิดเครื่อง สาย I2C หลวม ~1 s ต้องปิดเปิดบอร์ด · `IMU ZERO` ที่ค้างอยู่ตอนนั้นไม่ได้รับคำตอบ | ยืนยัน | ใช่ |
| 3 | `web/js/monitor.js:1876` (`clearLog`) | รีเซ็ต `recSince` แต่ไม่รีเซ็ต `recSlot` → กด Clear ระหว่างบันทึกแบบเว้นช่วง จะไม่มีแถวเข้า log นานเท่าเวลาที่บันทึกมาก่อนหน้า (ป้าย REC ยังขึ้น) แก้: `state.recSlot = -1` | ยืนยัน | ไม่ |
| 4 | `web/js/wifi-link.js:62-74` | คิวคำสั่งไม่มี timeout/`AbortController` และ `close()` ไม่ยกเลิกคิว: คำสั่งค้างขวางคำสั่งถัดไป และคำสั่งเก่ายังถูกส่งหลังตัดการเชื่อมต่อ (อาจไปถึงบอร์ดหลังคำสั่งใหม่ เช่น LED ที่เพิ่งเปิดถูกปิด) | ยืนยัน (กลไก) | ไม่ |
| 5 | `firmware/robot/robot.ino:774` | client SSE ที่ช้าถูกข้ามไป `txEventStart` ขณะ `k.pos` อยู่กลางบรรทัด → สองบรรทัดต่อกันเป็นบรรทัดเสีย · ระยะเผื่อ 512 ไบต์แคบ (mode 3 + TIMING ใช้ ~410 ต่อรอบ) | ยืนยัน (ตรรกะ) | ใช่ |
| 6 | `web/js/calib-model.js:507` (`solvePose`) | rms หารด้วย `rows.length * N_PD` ทั้งที่ข้าม PD ไปหนึ่งตัว (ควรใช้ `nVal`) ได้ 0.068 แทน 0.083 · แสดงในหน้า tilt-test และคอลัมน์ `rss_rms` · `solveTilt` หารถูกแล้ว | ยืนยัน | ไม่ |
| 7 | `web/js/monitor.js:702-704` | การเฉลี่ย RSS สำหรับ PC tilt กรองแค่ x, y, yaw: หลังเปิด/ปิด LED สองรอบแรกเฉลี่ยปนกับ 0 → pitch/roll กระโดด (จอและ `pc_*`) · z เปลี่ยนไม่ถูกตรวจ · ค่าใน `rssBuf` ไม่มีอายุ (WiFi หลุดแล้วต่อใหม่) | ยืนยัน | ไม่ |

## ช่องโหว่ของ test
test ไม่ได้ผูกเรขาคณิตของแบบจำลองแสงใน `robot.ino` (`tests/calibrate.test.js:43-46` ตรวจแค่ผลคูณ gamma กับบรรทัด `return`)
การแก้ `robot.ino` ต่อไปนี้ `npm test` ยังผ่านครบ (ลองในสำเนาชั่วคราว):
- บรรทัด 153: `v` แถว 1 `-cos(be)*sin(al[1])` → `+`
- บรรทัด 290: `w1 = -s0*…` → `+s0*…`
- บรรทัด 292: `cosPsikl = -(…)` → `+(…)`
- บรรทัด 151: `uk` z `-1.0` → `1.0`
- บรรทัด 293: `cosPsikl > COS_FOV` → `> 0.5f`
- บรรทัด 324: Jacobian `/(2.0f*eps)` → `/eps`
- บรรทัด 568: gyro `raw[4 + IMU_AXIS[i]]` → `raw[3 + …]` (อ่านอุณหภูมิเป็น gyro X)
- บรรทัด 512: กลับเครื่องหมาย `IMU_SIGN` · ข้อความ `# IMU ok`, `# PD <n> low, skipped`

ตอนตรวจ ค่าคงที่ รูปแบบข้อความ และเครื่องหมาย pitch/roll ของ firmware กับหน้าเว็บตรงกันทุกตัว

## เล็กน้อย
- `monitor.js:1142`, `:2505`: ปุ่ม "ล้างศูนย์" การเอียงถูกซ่อนเมื่อบอร์ดส่ง pitch/roll แต่ `zeroTilt()` ยังตั้ง `tiltZero` จากค่า PC → ค่าเทียบจาก photodiode ค้างค่าศูนย์เดิม · `zeroTilt()` (726-729) เฉลี่ยตัวอย่างที่ `pcAtLimit` ด้วย
- `monitor.js:746-756` (`clearData`): ไม่รีเซ็ต `zZero`/`tiltZero` → ค่าศูนย์จาก Demo ติดไปถึงบอร์ดจริง (แค่การแสดงผล)
- `monitor.js:685`: `RSS_FRESH = 400` ms (~8 รอบ) หลวม ถ้าบรรทัดหายเป็นช่วง RSS อาจจับคู่กับ Quadrant ของรอบหลัง (อ่านโค้ด) ควรใกล้ ~100 ms
- `monitor.js:1097-1107`: `zZeroRow`/`zZeroNote` ค้างหลังล้างข้อมูลจนกว่าจะมีตัวอย่างแรก · `:2613` tooltip "3D not available" ไม่เปลี่ยนตามภาษา
- `tools/fake-robot.js:51-67`: ไม่รู้จัก `IMU`, `IMU ZERO`, `IMU 0|1` และไม่ส่งบรรทัด 6 ค่า · `MODE 9` เงียบ (firmware ตอบ `# MODE <ค่าปัจจุบัน>`) · `res.write` ไม่ดู backpressure
- `wifi-link.js:21-30` (`normalizeHost`): `8080` → `http://0.0.31.144`, `192.168.42` → `http://192.168.0.42` แทนที่จะแจ้ง `errWifiHost`
- `calib-page.js:441`, `calib-model.js:346`: เปิด CSV ของหน้า tilt-test ในหน้า calibrate → จุดเอียงถูกนับเป็นจุดระดับ (ทับจุดระดับที่ x, y เดียวกัน)
- `tilt-test.js:47-49` (`samePlace`): yaw 180 กับ −180 (และ 360 กับ 0) ไม่ถูกนับเป็นที่เดียวกัน · โหมด leave-one-out ใช้แบบจำลองคนละชุดกับจุดระดับและจุดเอียง (`:107`, `:126`)
- `tilt-test.js:128-129`: จุดที่มีแค่ `roll` (ไม่มี `pitch`) ได้ `change.pitch = NaN` (เฉพาะเรียกจาก Node ตรง ๆ)
- `calib-model.js:121-131`: บรรทัด serial แรกที่ขาดครึ่งยังมี 27 ช่อง จึงถูกอ่านเป็น RSS (ค่าแรกอาจเป็น 512) · WiFi ไม่เป็น
- `calib-page.js:144-147`: `pdReset()` ไม่ล้าง `pd.last` → ปุ่ม "ตั้งค่าอ้างอิง" ใช้ค่าของ session ก่อน
- `calib-model.js:560`: `selectLeds(rss, null)` ไม่เลือกดวงไหนเลย · `solvePose` ให้คำตอบจาก LED ดวงเดียว (3 ค่า 6 ตัวแปร) โดยไม่เตือน
- `calib-page.js:439`, `tilt-page.js:381`: `f.text().then()` ไม่มี `.catch` · `calib-page.js:46`, `tilt-page.js:50`: `localStorage` ที่เป็น JSON ถูกต้องแต่ไม่ใช่อาร์เรย์ของ pose ทำให้ render แรกพัง · `calib-page.js:42`: ค่า `null`/2.5 ผ่านตัวกรอง LED แล้ว `presetPoses` พัง
- `robot.ino:627`: `IMU ZERO` ที่มีช่องว่างท้าย/ตัวเล็กถูกเมินโดยไม่ตอบ · `:737`: `strstr(r + 9, "c=")` ค้นทั้งคำขอ (`/cmd?abc=` ก็ถูกรับ) · `:642-648`: บรรทัด serial เกิน 31 ตัวอักษรถูกตัดแล้วยังทำงาน
- `robot.ino:806`, `:897`: `T` ของ EKF มาจาก `millis()` ต้นรอบ ไม่ใช่ `end - lastEnd` จึงช้าไปหนึ่งรอบเมื่อมี jitter (ผลน้อย)
- `tools/eval-error-budget.js:37`: percentile แบบ nearest-rank (median ของ 12 จุด = ตัวที่ 6, P95 = ค่าสูงสุด) ส่วน `eval-drone.js` แบบ interpolate เทียบกันตรง ๆ ไม่ได้ · `:125` `lowPd()` ไม่รับ `m`/`beta` ของส่วน C
- `tools/eval-drone.js:89,105`: ค่า z คลาดที่ z = 0 ต่ำกว่าจริงเพราะ `solvePose` ไม่ให้ z ติดลบ → แถว 0 cm ของตารางใน `firmware/robot/README.md` ("Towards a drone") ดูดีเกินไป ต้องเพิ่มหมายเหตุ

## ยังไม่ได้ยืนยัน (อ่านโค้ดอย่างเดียว ต้องทดสอบบนบอร์ด)
- `robot.ino:552-581`: MPU6050 ที่รีเซ็ตตัวเอง (ไฟตก) กลับเข้า sleep ยังตอบ I2C แต่ข้อมูลเป็น 0 → firmware รายงาน pitch/roll = −ค่าศูนย์ และส่งเข้า `setTilt()` · ไม่มีการตรวจขนาดของ accelerometer หรือเขียน register 0x6B ซ้ำ
- `robot.ino:769`, `:705`: คำขอ HTTP ยาวเกิน 255 ไบต์ถูกตอบแล้ว `stop()` โดยยังมีข้อมูลค้างใน socket → lwIP อาจปิดด้วย RST ทำให้ `fetch` ของ `/cmd` ล้มเหลวทั้งที่คำสั่งทำงานแล้ว
- "ประมาณ 1 s" ของ `# IMU lost` อาจนานกว่านั้นถ้า I2C timeout แทน NACK

## ตรวจแล้วไม่พบปัญหา
- firmware: ISR/ring buffer, overflow ของ demodulation, ขอบเขตอาร์เรย์, ปิด LED ทุกดวง (ไม่หารด้วยศูนย์), ดัชนี/เครื่องหมาย/clamp ของ EKF, คณิตศาสตร์ `setTilt()`, การวนของ `micros()`/`millis()`, CORS
- Monitor: CSV เป็นค่าดิบ, การแปลงหน่วย, ตัวจำกัด 72,000 จุด, มุมวนที่ ±180, กล้อง 3D, การปล่อย serial port, id ของ element, คีย์ I18N, ไม่มี XSS
- calibration: หน่วยและเครื่องหมาย yaw, การแก้ `opts`, LM, `lowPd`/`selectLeds` กรณีขอบ, CSV (BOM/CRLF/ไฟล์เก่า)
- `eval-drone.js`: ตรรกะ `model()`/`synth()`/`solve()`/quantile ถูกต้อง
