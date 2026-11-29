# ParkBot

A small self-parking robot built on an ESP32. The robot drives along a row of parked "cars", finds an empty bay with an ultrasonic sensor, lines itself up, turns 90° and drives into the bay. A second ESP32-CAM board streams live video over Wi-Fi.

```
parkbot/
├── bot_1/bot_1.ino          # SelfParkBot: the parking robot (ESP32 DevKit)
└── bot_2/bot_2/bot_2.ino    # Camera board: Wi-Fi video server (ESP32-CAM)
```

---

## bot_1: SelfParkBot (v1.3.0)

### Hardware

| Part | Purpose |
|---|---|
| ESP32 DevKit (30-pin) | Main controller |
| L298N motor driver + 2WD chassis | Drive (left/right DC motors) |
| SG90 servo | Turns the sensor to look front, left or right |
| HC-SR04 ultrasonic sensor | Measures distance |
| BOOT button (GPIO 0), on-board LED (GPIO 2) | Start/abort and status |

**Pin map** (defined in [bot_1.ino:48-54](bot_1/bot_1.ino#L48-L54)):

| Signal | GPIO |
|---|---|
| Left motor ENA / IN1 / IN2 | 25 / 26 / 27 |
| Right motor ENB / IN3 / IN4 | 13 / 32 / 33 |
| Servo signal | 18 |
| HC-SR04 TRIG | 19 |
| HC-SR04 ECHO | 34 (input-only pin, **use a 5 V → 3.3 V voltage divider**) |
| Button | 0 (BOOT) |
| LED | 2 |

### Track it is tuned for

- Board 71 × 96 cm, bays 23 cm wide × 30 cm deep, driving lane ~41 cm.
- Robot 27 cm long × 15 cm wide.
- By default the bays are on the robot's **left**. Set `PARK_ON_RIGHT = true` if they are on the right.

### Building and uploading

1. Arduino IDE, board **"ESP32 Dev Module"** (Arduino-ESP32 core 2.0.x or 3.x both work).
2. Install the **ESP32Servo** library from the Library Manager.
3. Open `bot_1/bot_1.ino`, upload, open the Serial Monitor at **115200 baud**.

### How it parks

1. **Start**: press BOOT (or send `g`). It waits 2 s so your hand isn't mistaken for a parked car.
2. **Search**: it moves forward in short timed steps. After each step it turns the sensor sideways to measure the distance to the row of bays, and every 3rd step it also looks ahead at the end wall.
   - It must first see a parked car close beside it (`ROW_SEEN_MAX_MM`) before any gap counts.
   - A side reading further than `ROW_DIST_TARGET_MM + MIN_BAY_DEPTH_MM` (330 mm) means "free". Two readings in a row in either direction are needed to accept a change, which filters out glitches.
   - A gap is accepted once it measures at least `MIN_GAP_MM`. An empty bay at the end of the row also counts: the end wall closes the gap.
3. **Steering**: while driving past parked cars, a PD controller keeps the robot `ROW_DIST_TARGET_MM` (130 mm) from the row by giving one wheel slightly more speed than the other. Across gaps it drives straight.
4. **Self-calibration**: the robot compares how much closer the end wall got with the number of steps it took, so it learns the real mm-per-step on every run.
5. **Align**: it moves back (or forward) until the wheel axle is at the centre of the gap. It does this by watching the front-sensor distance (closed loop), or by counting steps if the front reading is lost.
6. **Turn**: it spins in place 90° toward the bay (a timed move of `TURN_90_MS`).
7. **Park**: it creeps forward in 10 mm steps until it is `PARK_STOP_MM` (45 mm) from the back wall. If the echo disappears right at the wall it treats that as arrived, and with no back wall at all it stops after a fallback depth.

### Code structure

The program is a **non-blocking state machine**. `loop()` runs every ~1 ms. It stops motors whose timed move has finished, handles serial and button input, updates the LED, and calls `runState()` only after the current move or servo swing has finished (`holdUntilMs`).

| Section | What it does |
|---|---|
| `USER CONFIGURATION` | All tunable constants: pins, motor PWM and trim, servo angles, robot and track dimensions, search, steering and timing parameters |
| `DERIVED / CHECKS` | Computed values plus `static_assert`s that refuse to compile with settings that can't work (e.g. robot would scrape the row) |
| `MOTORS` | `driveMotor`, `setDrive`, `moveFor` (timed, non-blocking move), `serviceMotor`; handles both ESP32 core 2.x and 3.x PWM APIs |
| `SERVO + SONAR` | `aimServo`, `readOnceMm` (one ping), `readDistanceMm` (median of 3) |
| `STATE HELPERS` | `enterState`, `failStop`, `beginRun`, `startAlign` (works out where the axle should stop) |
| `GAP LOGIC` | `analyzeSide` (row and gap detection), `updateSteer` (PD steering), `autoCalibrate` (step-size estimate) |
| `STATE MACHINE` | `runState()`, the main `switch` over the states below |
| `INPUT` | Button debounce, serial commands, calibration routines, LED patterns |
| `SETUP / LOOP` | Safe pin init, boot diagnostics (reset reason, brownout warning), servo init, sonar self-test |

**States:**

```
IDLE → AIM_FRONT → READ_FRONT → AIM_SIDE → READ_SIDE → STEP ─┐
            ▲                                                │
            └────────────────────────────────────────────────┘
                     (gap found) → BACK → TURN → AIM_PARK → PARK → DONE
   any error / abort / timeout (120 s) → FAIL
```

### Serial commands

| Key | Action |
|---|---|
| `g` | Start a run (or reset back to idle after DONE/FAIL) |
| `s` | Abort the current run |
| `d` | Print front / left / right distances (idle only) |
| `f` | Drive 10 forward steps; check it goes straight (idle only) |
| `r` / `l` | Spin right / left for `TURN_90_MS`; adjust until it is exactly 90° (idle only) |

**BOOT button:** start when idle, abort while running, reset after DONE/FAIL.

**LED:** slow blink = ready, solid = running, medium blink = parked, fast blink = error.

### Calibration checklist

1. `d`: hold your hand on each side to check the servo angles. If "right" reacts to the left side, swap `SERVO_RIGHT_DEG` / `SERVO_LEFT_DEG`.
2. `f`: if the robot curves, adjust `LEFT_SCALE_PCT` / `RIGHT_SCALE_PCT`. If a wheel spins backwards, flip `LEFT_INVERT` / `RIGHT_INVERT`.
3. `r` / `l`: tune `TURN_90_MS` until the spin is exactly 90°. This is the only timing value that still needs tuning by eye.
4. Measure `SENSOR_AHEAD_OF_AXLE_MM` (servo shaft to driven-wheel axle). If it turns into the bay too early or too late, fine-tune with `ALIGN_OFFSET_MM`.
5. Set `DEBUG_LOG = true` for detailed steering and state output.

### Common failure messages

| Message | Likely cause |
|---|---|
| `no parked car seen at the side` | Wrong `PARK_ON_RIGHT` or servo side angle |
| `nothing to see: no end wall ahead and nothing beside me` | Robot isn't placed on the track |
| `path blocked ahead; no suitable gap found` | Reached the end wall without finding a wide enough bay |
| `bay obstructed after turning` | Misaligned turn, or something is in the bay |
| `BROWNOUT reset` (at boot) | Power supply too weak for motors and servo |

---

## bot_2: Camera board (ESP32-CAM)

`bot_2.ino` is based on Espressif's **CameraWebServer** example. On boot it:

1. Configures the camera pins (from `board_config.h`) and sets resolution, pixel format and frame buffers. It uses PSRAM if available. The format is currently `RGB565` at 240×240 (the face-detection setting); switch to `PIXFORMAT_JPEG` for smoother streaming.
2. Applies sensor fixes for some modules (e.g. flipping the OV3660 image, mirroring on M5Stack boards).
3. Connects to Wi-Fi using `ssid` / `password`.
4. Calls `startCameraServer()` and prints the board's IP. Open `http://<that-ip>` in a browser to view the camera.

`loop()` does nothing, because the web server runs in its own background task.

### Before building

- **Missing files:** the sketch includes `board_config.h` and calls `startCameraServer()` / `setupLedFlash()`. Those come from the example's other files (`board_config.h`, `camera_pins.h`, `app_httpd.cpp`, `camera_index.h`), which aren't in this repo yet. Copy them from *File → Examples → ESP32 → Camera → CameraWebServer* into `bot_2/bot_2/`, and select your camera model (e.g. `CAMERA_MODEL_AI_THINKER`) in `board_config.h`.
- Set your own Wi-Fi name and password at [bot_2.ino:13-14](bot_2/bot_2/bot_2.ino#L13-L14).
- Board: "AI Thinker ESP32-CAM" (or your module), with PSRAM enabled.

The two boards don't communicate with each other: the camera only provides a live view of the robot.
