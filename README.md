# ESP32 Quadcopter

I assembled an F450 quadcopter with an ESP32 flight controller running [esp-fc](https://github.com/rtlopez/esp-fc). I wrote the ESP32-S3 transmitter that connects my Logitech F310 gamepad to the aircraft. It took off, hovered and flew outdoors under manual control with self-level stabilization. I also flew it with barometer altitude hold.

**Project by Vraj Patel · July to August 2026** · Write-up and flight sim: [originalgoodusername.github.io/projects/quadcopter/](https://originalgoodusername.github.io/projects/quadcopter/)

![Assembled F450 quadcopter](media/assembled-quadcopter.jpg)

<!-- HERO SLOT: when flight footage exists, put a short takeoff-and-hover GIF at media/flight.gif and show it above the still photo. -->

## Features

- **Gamepad transmitter:** an ESP32-S3 reads the F310 as a USB host and sends eight RC channels over ESP-NOW to esp-fc's built-in receiver.
- **Stick shaping:** deadzones, cubic expo, per-axis rates and a throttle slew limit.
- **Safe arming:** throttle down plus RB to arm, LB to disarm, automatic disarm if the gamepad is unplugged.
- **Altitude hold toggle:** RT requests esp-fc's barometer altitude hold. On engage, the transmitter keeps sending centre throttle (1500), which esp-fc treats as hold, until the stick is back at centre.
- **ESC calibration tool:** calibrates all four ESCs at once using the flight controller's BOOT button.
- **Link-loss stop:** cutting the wireless link stopped all four motors in testing.

## Hardware

| Part | Notes |
|---|---|
| F450 frame | Bought kit |
| 4 × A2212 brushless motors | About 1000 KV |
| 4 × 40 A ESCs | 2 to 4S, 5 V BEC |
| 1045 propellers | Two clockwise, two counter-clockwise |
| 3S LiPo | Flight battery |
| ESP32 dev board | Flight controller running esp-fc |
| MPU-6500 IMU, BMP280 barometer, QMC5883L magnetometer | I2C on SDA 21, SCL 22 |
| ESP32-S3 dev board | Transmitter, USB host for the gamepad |
| Logitech F310 | Pilot input, switch set to D |

ESC signal pins are GPIO 13, 25, 14 and 27.

## Architecture

```mermaid
flowchart LR
    G[Logitech F310] -->|USB HID| T[ESP32-S3 transmitter]
    T -->|ESP-NOW, 8 channels, every 20 ms| FC[ESP32 running esp-fc]
    S[MPU-6500, BMP280, QMC5883L] -->|I2C| FC
    FC -->|PWM| E[4 × 40 A ESCs] --> M[4 × A2212 motors]
```

Channels are AETR: 0 roll, 1 pitch, 2 throttle, 3 yaw, 4 arm (AUX1) and 6 altitude-hold request (AUX3). Flight stabilization, sensor fusion, PID control and motor mixing come from esp-fc. My code is the transmitter, the ESC calibration utility and the integration.

## Files

| Path | Purpose |
|---|---|
| [firmware/tx_s3_espfc/](firmware/tx_s3_espfc/) | F310 transmitter for the esp-fc receiver |
| [tools/fc_esc_calibrate/](tools/fc_esc_calibrate/) | Four-ESC throttle-range calibration |
| [experiments/arduino-flight/](experiments/arduino-flight/) | Separate, untested Arduino flight controller and raw ESP-NOW transmitter |
| [docs/SETUP.md](docs/SETUP.md) | Board settings, dependencies and controls |
| [docs/TESTING.md](docs/TESTING.md) | Observations from the completed esp-fc build |

## Setup and build

**Remove all propellers for bench checks and ESC calibration.**

1. Open each `.ino` in its matching sketch folder in the Arduino IDE.
2. **Transmitter:** board "ESP32S3 Dev Module" with USB CDC On Boot disabled. Install [EspUsbHost](https://github.com/tanakamasayuki/EspUsbHost) and rtlopez's [espnow-rclink](https://github.com/rtlopez/espnow-rclink) (the sketch expects the flattened `Transmitter.h` include). Plug the F310 (switch on D) into the native USB port; power and serial go through the UART port. With this wiring, never plug the native port into a PC.
3. **Binding:** power the transmitter first, then the flight controller. It binds automatically.
4. **ESC calibration:** board "ESP32 Dev Module" with ESP32Servo. The sketch sends 2000 µs on all four outputs at 500 Hz as soon as it boots; press BOOT (GPIO 0) after the calibration tones to drop to 1000 µs. Follow the full battery and USB sequence in the source, then restore the flight firmware.
5. **Flying:** hold throttle down and press RB to arm; LB disarms; RT toggles the altitude-hold request. Check channel directions and mode assignments in the configurator with props off.

Full details: [docs/SETUP.md](docs/SETUP.md).

## Status

- **Flight tests:** I wired the three I2C sensors, checked the gamepad channels in the receiver monitor and calibrated all four ESCs. I checked motor mapping and spin direction before flying the esp-fc build. [Test notes](docs/TESTING.md).
- **Not flown:** `experiments/arduino-flight/` (complementary filter, cascaded angle and rate PID, quad-X mixer, barometer hold). It is marked untested. The calibration utility and the experimental flight controller label the first two motor positions differently, so confirm physical motor mapping before using it.

![Betaflight Configurator Setup tab with a tilted quadcopter model](media/betaflight-configurator.jpg)

Betaflight Configurator setup view; the aircraft runs esp-fc. More [build photos](media/README.md).

## Credits

[esp-fc](https://github.com/rtlopez/esp-fc) provides the flight control. The transmitter uses [EspUsbHost](https://github.com/tanakamasayuki/EspUsbHost) for USB input and [EspNowRcLink](https://github.com/rtlopez/espnow-rclink) for the RC link. The calibration utility uses ESP32Servo.
