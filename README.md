# ESP32 TinyWhoop — Custom PCB and Firmware

<p align="center">
  <img src="drone/drone.png" alt="3D render of the custom ESP32 TinyWhoop PCB" width="720">
</p>

An original ESP32-C3 brushed quadcopter project: custom KiCad schematic and PCB files, production exports, and Arduino firmware for Wi-Fi phone control.

## Original design

The PCB, circuit design, and firmware were independently created from scratch by **Subhodeep Pal**. They are not copied from or based on another drone, PCB, or firmware project. Standard component specifications and package information are used where needed.

## Project contents

- [`drone/`](drone/) — KiCad schematic and PCB, project settings, libraries, 3D model, and design exports.
- [`drone/production/`](drone/production/) — BOM, component positions, netlist, and fabrication archive.
- [`esp32c3_drone_v2_4/`](esp32c3_drone_v2_4/) — ESP32-C3 Arduino flight-controller firmware.

## PCB and components

The design files and BOM include:

- ESP32-C3 module for flight control and Wi-Fi access-point operation.
- Four SI2302 N-channel MOSFET motor-driver stages for brushed motors.
- TP4056 single-cell Li-ion/LiPo charging circuit.
- USB-C receptacle, power switch, and external module/motor connectors.
- Schottky diodes, LEDs, resistors, and capacitors.
- Sensor headers/modules identified in the BOM, including GY-521 and HMC5883L connections.

The PCB was designed in **KiCad**. The project includes schematic, board layout, custom ESP32-C3 footprint/library files, and manufacturing-related exports.

> **Check the exact hardware revision before ordering or assembly:** the BOM files in the repository are not identical. Also, the firmware identifies an MPU6500 IMU, while the PCB BOM lists a GY-521 module/header. Confirm the sensor fitted to your board is compatible with the firmware and its I²C wiring.

## Firmware

The firmware is written for the **ESP32-C3 Arduino core** and is built using the **Arduino IDE**. It reads an MPU6500 over I²C, drives four brushed motors using 20 kHz PWM, and provides a phone-accessible control interface over Wi-Fi. It also includes calibration and setup tools, motor testing, and link-loss/failsafe handling.

### Build and upload

1. Install the ESP32 board support package in Arduino IDE.
2. Open [`esp32c3_drone_v2_4.ino`](esp32c3_drone_v2_4/esp32c3_drone_v2_4.ino).
3. Select **ESP32C3 Dev Module** and enable **USB CDC On Boot**.
4. Check the Wi-Fi credentials and pin/sensor configuration near the top of the sketch, then build and upload.
5. After upload, connect a phone to the configured drone Wi-Fi access point and open `http://192.168.4.1`.

## Safety

**Remove all propellers before powering the board, uploading firmware, or performing any motor, sensor, or setup test.** Check motor order and direction, sensor orientation, battery polarity, and failsafe behavior before any flight. Use a suitable protected single-cell battery and verify charger and motor-current ratings for your hardware.

## Author

**Subhodeep Pal** — original PCB, circuit design, and firmware.
