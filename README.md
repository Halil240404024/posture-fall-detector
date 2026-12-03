# Wearable Posture & Fall Detector (STM32 + MPU6050)

A low-cost wearable device that warns the user about bad posture and detects falls.
It is worn on the upper back, reads a 6-axis IMU at 100 Hz on an STM32 NUCLEO-F401RE,
and reports its state with LEDs, a buzzer and an OLED display.

Microprocessors course project - Biruni University, Fall 2026

![Block diagram](docs/images/blok_sema.png)

---

## Features

- **Posture tracking**
  - One-button calibration: the current position is saved as the upright reference
  - Mounting-independent: tilt is measured as the angle to the saved gravity vector
  - Warning after more than 5 s above 20 deg, hysteresis (back to normal below 15 deg)
  - "Upright %" statistic shown on the OLED
- **Fall detection** with a four-stage state machine
  - Free fall: `|a| < 0.5 g` for at least 60 ms
  - Impact: `|a| > 2.5 g` within 1 s (or `|a| > 3.5 g` without free fall)
  - Lying still: 2 s without motion inside a 6 s window
  - Orientation change of at least 45 deg compared to before the fall
  - 10 s countdown to cancel ("I am OK" button), otherwise emergency alarm
- **Sensor fusion**: start-up gyro bias and accelerometer scale calibration,
  complementary filter (alpha = 0.98) on the gravity vector
- **Self-recovery**: I2C and sensor are restarted after 5 read errors; sensor
  configuration is checked every second and restored if the sensor was reset
- **Non-blocking main loop** based on `HAL_GetTick()`
- **Feedback**: green / yellow / red LEDs, active buzzer, 128x64 OLED, serial log (115200 baud)

---

## Hardware

| Component | Model | Qty |
|---|---|---|
| Microcontroller board | STM32 NUCLEO-F401RE (Cortex-M4, 84 MHz) | 1 |
| IMU | MPU6050 (GY-521), 3-axis accelerometer + gyroscope | 1 |
| Display | 0.96" OLED, SSD1306, 128x64, I2C | 1 |
| LEDs | 5 mm green, yellow, red | 3 |
| Resistors | 330 ohm | 3 |
| Buzzer | 12 mm active buzzer | 1 |
| Push button | 6x6 mm tactile switch | 1 |
| Other | Mini breadboard, jumper wires, power bank, transparent box, elastic strap | - |

### Pin connections

| Component | Pin | Nucleo | STM32 |
|---|---|---|---|
| MPU6050 + OLED | VCC / GND | 3V3 / GND | - |
| MPU6050 + OLED | SCL | D15 | PB8 (I2C1) |
| MPU6050 + OLED | SDA | D14 | PB9 (I2C1) |
| Green LED (normal) | anode | D7 | PA8 |
| Yellow LED (posture) | anode | D6 | PB10 |
| Red LED (fall alarm) | anode | D8 | PA9 |
| LED cathodes | via 330 ohm | GND | - |
| Active buzzer | + | D9 | PC7 |
| External button | leg 1 / leg 2 | D2 / GND | PA10 (internal pull-up) |
| Blue USER button | on-board | - | PC13 |
| LD2 heartbeat LED | on-board | - | PA5 |
| Serial log | ST-Link virtual COM | - | PA2 / PA3 (USART2) |

I2C addresses: MPU6050 `0x68`, OLED `0x3C`.

![Pinout](docs/images/pin_semasi.png)

---

## Configuration

| Parameter | Value |
|---|---|
| System clock | 84 MHz (HSI + PLL) |
| I2C | 400 kHz (Fast Mode) |
| Accelerometer range | +-8 g |
| Gyroscope range | +-250 deg/s |
| Sampling rate | 100 Hz |
| Sensor DLPF | ~44 Hz |
| UART | 115200 baud, 8N1 |
| OLED refresh | 2 Hz |

All thresholds are defined as constants at the top of `Core/Src/main.c`
(`POSTURE_THRESHOLD_DEG`, `FREEFALL_G`, `IMPACT_G`, `FALL_ORIENT_CHANGE_DEG`, ...),
so they can be tuned without touching the logic.

---

## Build and flash

1. Install **STM32CubeIDE 1.19** (it includes CubeMX).
2. Clone this repository and open it in CubeIDE:
   *File -> Import -> General -> Existing Projects into Workspace*.
3. If you create the project from scratch instead, configure in CubeMX:
   - Board: NUCLEO-F401RE (default peripherals: USART2, LD2, B1)
   - I2C1: I2C mode, Fast Mode 400 kHz, pins **PB8 (SCL)** and **PB9 (SDA)**
   - Then replace `Core/Src/main.c` with the one in this repository.
4. Build (hammer icon) and Run (green play icon).
5. Open a serial terminal on the ST-Link virtual COM port at **115200 baud**.

LEDs, buzzer and the external button are configured in user code,
so they do not need to be set up in CubeMX.

---

## Usage

1. Power the board and keep it still for **2 seconds** (sensor calibration).
2. Sit upright and press the button: this position is saved as the reference.
3. Normal use:

| State | LED | Buzzer | OLED |
|---|---|---|---|
| Good posture | green | - | `GOOD` |
| Slouching (> 20 deg) | yellow | - | `SLOUCH` |
| Posture warning (> 5 s) | yellow blinking | short beep every 2 s | `SIT UP!` |
| Fall detected | red blinking | beep-beep | `FALL!` + countdown |
| Emergency (no response) | red solid | continuous | `HELP!` |

4. After a fall, press the button within 10 s to cancel the alarm.
   Pressing it during an emergency stops the alarm.

### Example serial output

```
=== Posture & Fall Detector: Step 7 - LEDs + OLED + button + buzzer ===
Wiring check: SCL(D15)=1  SDA(D14)=1  (both must be 1)
Found I2C device at 0x3C
Found I2C device at 0x68
MPU6050 ready.
Accel scale: 4227 LSB/g (datasheet: 4096 for +-8 g, 16384 for +-2 g)
>>> Calibrated: current position saved as upright posture.
[fall] free fall detected (min 0.16 g)
[fall] impact: 2.88 g
[fall] peak impact 8.90 g - checking if the person stays still...
[fall] lying still, orientation change 45.9 deg (limit 45.0)

!!!!!! FALL DETECTED !!!!!!
Press the blue button within 10 s if you are OK.
```

---

## How it works

### Posture state machine
![Posture FSM](docs/images/durus_fsm.png)

### Fall detection state machine
![Fall FSM](docs/images/dusme_fsm.png)

### Complementary filter
The gravity direction `g` is predicted with the gyroscope and corrected with the
accelerometer:

```
g_pred = g_prev - (w x g_prev) * dt
g      = normalize( 0.98 * g_pred + 0.02 * a / |a| )     (only when 0.7 g <= |a| <= 1.3 g)
```

With dt = 10 ms the filter time constant is about 0.49 s (cut-off about 0.32 Hz).

---

## Known limitations

- Thresholds were tuned with a limited number of tests and should be validated
  with more participants.
- The emergency alarm is local only (no phone / wireless notification yet).
- Prototype is built on a breadboard inside a plastic box.

## Future work

- Bluetooth Low Energy notification to a phone
- Custom PCB and LiPo battery for a smaller device
- Machine-learning based fall classification

---

## Project structure

```
Core/
  Src/main.c        application code (sensor, filter, state machines, LEDs, buzzer, OLED)
  Inc/main.h
Drivers/            STM32 HAL (generated by CubeMX)
docs/images/        diagrams used in this README and in the report
*.ioc               CubeMX configuration
```

## Team

- Eylül YERLİ
- Halilcan SAKALLI


