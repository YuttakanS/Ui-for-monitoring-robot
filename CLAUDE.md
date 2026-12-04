# CLAUDE.md

หุ่นยนต์ทรงพีระมิดหาตำแหน่งตัวเองจาก **LED 9 ดวง** ที่กระพริบคนละความถี่ โดยใช้ **photodiode 3 ตัว** บนหุ่น
firmware บน **Pico / Pico W** แยกสัญญาณของแต่ละ LED (demodulate) แล้วประมาณ x, y, yaw และ z ด้วย **EKF**
หน้าเว็บแสดงผลผ่าน **USB serial อย่างเดียว** (ไม่มี WiFi ตั้งแต่ PR #17)

- ประวัติการตัดสินใจและผลการทดลองทั้งหมดอยู่ที่ `docs/project-log.md` ให้อ่านเฉพาะเมื่อต้องรู้ว่า "ทำไม" ค่านั้นเป็นแบบนี้ **ห้ามเขียนประวัติเพิ่มในไฟล์นี้**
- คำอธิบาย firmware อยู่ที่ `docs/firmware-explained.md` ผลการวัดบนบอร์ดอยู่ที่ `firmware/robot/README.md`

## คำสั่ง
```bash
npm test                          # test ทั้งหมด (Node built-in, ไม่มี dependency) ต้องผ่านก่อน commit
npm run models                    # สร้างโมเดล 3D ใน web/models/ ใหม่
```
- หน้าเว็บ: เปิด `web/index.html` หรือ `web/calibrate.html` ใน Chrome/Edge (ใช้ Web Serial) ไม่มีขั้นตอน build
- Firmware: compile ได้ด้วย `arduino-cli` (มากับ Arduino IDE บน Windows ที่ `%LOCALAPPDATA%\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe`, `--fqbn rp2040:rp2040:rpipico` หรือ `rpipicow`, core rp2040 6.4.0) ให้ compile ในสำเนาชั่วคราว (ต้องมี `wifi_secrets.h` เฉพาะเมื่อ `USE_WIFI 1`) **ผู้ใช้เป็นคน upload และทดสอบบนบอร์ดเสมอ**

## โครงสร้าง
| path | หน้าที่ |
|---|---|
| `web/js/monitor.js` | หน้า Position Monitor: parse serial, แผนที่, 3D, กราฟเวลา, CSV (ส่วน pure logic ใช้ใน Node ได้) |
| `web/js/calib-model.js` | **แบบจำลองแสงของ firmware ใน JS** + การ fit ค่า calibrate (ใช้ร่วมกับ test) |
| `web/js/calib-page.js` | หน้า Calibrate |
| `firmware/robot/robot.ino` | firmware (โฟลเดอร์ต้องชื่อเดียวกับ `.ino`) · `wifi_secrets.h` อยู่ใน gitignore commit แค่ `.example.h` |
| `tools/` | `models-src/build_models.js` (`test_area.ma` เป็นฉาก Maya เก่า ไม่ใช้แล้ว) |
| `data/<YYYY-MM-DD>/` | ข้อมูลดิบที่วัดได้ **ห้ามแก้ไฟล์เดิม** ให้เพิ่มไฟล์ใหม่เท่านั้น |
| `web/vendor/` | three.js **ห้ามแก้** |

## Invariants (ห้ามทำผิด, test ส่วนใหญ่ตรวจให้)
1. **ค่าคงที่ต้องตรงกันระหว่าง `robot.ino` ↔ `calib-model.js` ↔ `monitor.js`**: `p`/`P`, `LED_NUM`/`ROW_LED`, `LED_ON`/`LEDS`, `PtxGamma`, `PD_GAIN`, `RSS_OFFSET`, `m`/`M`, `be`/`BETA`, `Fref`, `LED_USE_K`, กฎ `lowPd()` และ `selectLeds()` ถ้าแก้ฝั่งหนึ่ง ต้องแก้ทุกฝั่งใน commit เดียวกัน แล้วรัน `npm test`
2. **รูปแบบ serial**: `Quadrant <n>: <x cm>, <y cm>, <yaw°>[, <z cm>[, <pitch°>, <roll°>]]` (pitch/roll มีเฉพาะเมื่อมี IMU, ไม่มี IMU = 4 ค่าเหมือน `main`) ค่าที่ 3 คือ yaw ของหุ่น (±180) ถ้าไม่มี z ให้ถือว่า z = 0 คำตอบของคำสั่งขึ้นต้นด้วย `# ` บรรทัด RSS (27 ค่า) ให้ข้ามโดยไม่นับเป็น error
3. **CSV export เป็นค่าดิบเสมอ** (cm ตามที่ firmware ส่ง, ไม่ shift z) header บน `main`: `timestamp_iso,t_ms,quadrant,x,y,incidence_angle_deg,source,z` · บน `feature/task-5-imu` ต่อท้ายด้วย `,pitch_deg,roll_deg,pc_pitch_deg,pc_roll_deg` (ผู้ใช้เลือก 2026-12-04: 8 คอลัมน์แรกต้องเหมือน `main` ทุกตัวอักษร) ห้ามเปลี่ยนชื่อหรือลำดับคอลัมน์โดยไม่ถาม (ชื่อ `incidence_angle_deg` ผิดความหมายแต่ต้องคงไว้)
4. **หน่วย**: firmware และข้อมูลภายในใช้ cm ส่วน dropdown หน่วยแปลงแค่ตอนแสดงผล `calib-model.js` และ `robot.ino` ใช้ m
5. **แกน**: +X ขวา, +Y ขึ้น (มองจากฝั่ง Q3/Q4) ไม่หมุนแกน แผนที่ใช้ scale คงที่ Quadrant: Q1 = (+,+) แล้วทวนเข็ม
6. **ความถี่ LED ต้องเป็นพหุคูณของ 100 Hz** (ตาราง sin/cos 250 ค่า ที่ 25 kHz)
7. **localStorage keys** ขึ้นต้นด้วย `ra.` ถ้าเปลี่ยนความหมายของค่าที่เก็บ ให้เพิ่ม `.v<n>` (เช่น `ra.leds.v2`) แทนการใช้คีย์เดิม

## ฮาร์ดแวร์ (ค่าที่ใช้อยู่)
LED สูงจาก photodiode 92 cm · แกน x ห่าง ±50 cm · **แกน y ห่าง ±51.5 cm** · LED 4 = origin · Cree XLamp CMA1306 (`m = 1`)

| | x = −50 | x = 0 | x = +50 |
|---|---|---|---|
| **y = +51.5** | LED 8 · 4100 Hz | LED 7 · 3700 Hz | LED 6 · 3100 Hz |
| **y = 0** | LED 5 · 2900 Hz | LED 4 · 2300 Hz | LED 3 · 1900 Hz |
| **y = −51.5** | LED 2 · 1700 Hz | LED 1 · 1300 Hz | LED 0 · 1100 Hz |

- หุ่นเป็นพีระมิดฐานสามเหลี่ยม หน้าเอียง 35° ทำให้ normal ของ PD ทำมุม `be = 55°` จากพื้น ฐานกว้าง 8.7 cm · PD0/1/2 = GP28/27/26
- yaw 0° = PD1 หันไป +X ค่าบวก = ตามเข็มนาฬิกา (ยังไม่ยืนยันกับหุ่นจริง ปรับที่ `HEADING_SIGN`/`HEADING_OFFSET`)
- คานเหล็กหนา 3 cm อยู่ใต้แถว y = ±51.5 จุดที่วางบนคานให้กรอก z ฐานหุ่น = 3 ตอน calibrate
- คำสั่ง serial: `MODE <1|2|3>` (1 = RSS, 2 = พิกัด (ค่าเริ่มต้น), 3 = ทั้งสองอย่าง) · `LED <n> <0|1>` · `USE <k>` (ใช้ LED ที่แรงที่สุด k ดวง, ค่าเริ่มต้น 6) · `TIMING <0|1>` (`WIFI` ใช้ได้เฉพาะ `USE_WIFI 1`) · เฉพาะ `feature/task-5-imu`: `IMU ZERO` (ตอบ `# IMU ZERO ...` หรือ `# IMU ZERO failed`) · `IMU <0|1>` (ค่าเริ่มต้น 0, ใช้การเอียงใน EKF ก็ต่อเมื่อ `IMU 1` และ ZERO แล้วตั้งแต่บูต; หน้า Monitor ส่งตามสวิตช์ในหน้าตั้งค่า) · `IMU` (สถานะ)
- รอบอัปเดต 20 Hz (ring buffer, demod ทุก 1250 ตัวอย่าง) · baud 115200

## สถานะและปัญหาที่รู้แล้ว (อัปเดตทุกครั้งที่สถานะเปลี่ยน ให้แทนที่ข้อความเดิม อย่าเพิ่มต่อท้าย)
- **ไม่มี WiFi บน `main` (อาจารย์ต้องการ, PR #17 merge 2026-12-02):** `USE_WIFI 0` (โค้ด WiFi ยังอยู่ใต้ `#if USE_WIFI` ใน `.ino`) หน้าเว็บไม่มีปุ่ม/ช่องที่อยู่ WiFi · `wifi-link.js`, `fake-robot.js` ถูกลบ (ยังอยู่ใน history) · **ห้ามเพิ่ม WiFi กลับโดยไม่ถาม** · firmware ฉบับนี้ใช้วัด `data/2026-12-02/validate/` บนบอร์ดแล้ว (x/y คลาดเฉลี่ย 3.1 cm, yaw 4.5°)
- `main` = 9 LED, **ไม่มี tilt, ไม่มี WiFi** (revert เมื่อ 2026-11-26) งาน pitch/roll อยู่ใน `feature/task-3-tilt-9led`, `feature/task-4-pd-error-budget`, `feature/task-3-tilt-pc` **ห้ามเปิด `ESTIMATE_TILT` หรือ merge งาน tilt** จนกว่าแบบจำลองจะคลาด ≲ 3% และทิศทาง LED คลาด ≲ 2–3°
- **`feature/task-5-imu`** = งาน IMU (MPU6050) + tilt ในแบบจำลอง **ไม่มี WiFi แล้ว** (merge `main` 2026-12-04) ยังไม่ทดสอบ IMU บนบอร์ด · **ผู้ใช้ให้ `main` นิ่งไว้ก่อน: งาน IMU ทั้งหมดอยู่บน branch นี้ ห้ามเปิด PR เข้า `main`** · เป้าหมายคือใช้กับ drone หุ่นจึงต้องเอียงได้ (ผู้ใช้ยืนยัน 2026-12-02)
- calibrate ล่าสุด: `data/2026-11-25/calib_105643.csv` (บน PC x/y คลาดราว 4 cm) **ยังไม่ได้ยืนยันบนบอร์ด**
- **PD2 (GP26) สาย/ขั้วต่อหลวม** อ่านได้ 1/4–1/3 ของค่าที่ควรเป็นเป็นบางช่วง firmware ข้าม PD ที่ต่ำด้วย `SKIP_LOW_PD` (`PD_LOW_RATIO = 0.40`) ถ้าข้อมูลดูแปลก ให้สงสัยสายก่อน
- จุดบนคาน (y = ±50) ทำให้แบบจำลองคลาดเพิ่ม (สาเหตุยังไม่รู้: แสงสะท้อน / ขอบ FoV / สาย) ตัดสาเหตุ "หุ่นเอียง" ออกแล้ว
- งานที่รอผู้ใช้วัด: ซ่อม PD2 แล้ววัดซ้ำ → เปิด LED ทีละดวง → หมุนหุ่น 0/±60/±120/180° → calibrate บนพื้นใหม่

## กฎ Git
- ห้าม commit หรือ push เข้า `main` โดยตรง ห้าม `--force` ไป `main` ห้ามลบ branch ถ้าไม่ได้รับคำสั่งชัดเจน
- ตั้งชื่อ branch เป็น `feature/task-<เลข>-<ชื่อสั้น>` ใช้ Conventional Commits (`feat(web): …`, `fix(firmware): …`) ถ้ามี issue ให้อ้างอิง `(#12)`
- **ก่อน `git push` หรือ `gh pr create` ให้สรุปสิ่งที่จะส่ง และรอผู้ใช้ยืนยันเสมอ**
- ห้าม commit ความลับ (`.env`, `*.pem`, `wifi_secrets.h`, API key) ถ้าพบความลับในโค้ด ให้แจ้งผู้ใช้ทันที อย่าแก้เอง

## วิธีทำงาน
- **วางแผนก่อน**: งานที่แก้หลายไฟล์ หรือแตะ firmware / ค่า calibrate ให้สรุปแผนสั้น ๆ แล้วรอยืนยัน
- **ห้ามเปลี่ยนค่าคงที่ทางฟิสิกส์ (`PtxGamma`, `PD_GAIN`, `RSS_OFFSET`, `m`, `be`, `sigma2`, `Q0`) เองโดยไม่ถาม** เมื่อเปลี่ยน ให้ใส่ค่าเดิมเป็นคอมเมนต์ใน `robot.ino` เพื่อย้อนกลับได้
- **ทุกข้ออ้างเรื่องความแม่นต้องมีตัวเลข**: ระบุว่าได้มาจาก "บน PC (leave-one-out)" หรือ "บนบอร์ด" และข้อมูลไฟล์ไหน อย่าเรียกค่าที่ได้บน PC ว่าใช้งานได้จริง
- **การ optimize firmware ต้องวัดก่อนและหลัง** ด้วย `TIMING 1` (`# T wait= demod= ekf= total=` เป็น ms) และต้องมี test ใน `tests/firmware-math.test.js` ที่พิสูจน์ว่าผลทางคณิตศาสตร์เท่าเดิม
- หลังแก้โค้ด ให้รัน `npm test` และรายงานผล ถ้าแก้ firmware ให้ compile ด้วย `arduino-cli` แล้วบอกผู้ใช้ว่าต้อง upload ทดสอบอะไรบ้าง
- งาน UI ให้ทดสอบด้วยปุ่ม Demo ก่อน (ไม่มีหุ่นจำลองแล้ว `fake-robot.js` ถูกลบไปพร้อม WiFi)
- จบงานให้สรุปเป็น bullet สั้น ๆ: ทำอะไรไป, ไฟล์ที่แก้, ผล test, สิ่งที่รอผู้ใช้ทำ
- เมื่อผู้ใช้ตัดสินใจเรื่องใหม่ ให้แก้หัวข้อ "สถานะ" หรือ "Invariants" ในไฟล์นี้ (สั้น ๆ) และเพิ่มรายละเอียดลง `docs/project-log.md`

## ทีม Agent (ใช้เมื่องานใหญ่, sub-agent ไม่เกิน 3 ตัว)
- **Headcode** (Fable 5.2): วางแผน แตกงาน กำหนดเกณฑ์ว่างานเสร็จ ไม่เขียนโค้ดเอง
- **Builder** (Opus 5.5): เขียนโค้ดทั้งหมดตามแผน รัน `npm test` ก่อนส่ง
- **Reviewer** (Sonnet 5.5): ตรวจ **เฉพาะ diff + spec** (ไม่ดูเหตุผลของ Builder) โดยเน้น invariants ข้อ 1–3 แล้วส่ง bug กลับไปให้ Builder
- ห้ามให้สอง agent แก้ไฟล์เดียวกันพร้อมกัน ถ้าจำเป็นต้องทำงานคู่ขนาน ให้ใช้ git worktree
