# Teensy 4.0 / 4.1 Pneumatic Cylinder & Valve Controller (Z-Axis / Pen Actuator)

This firmware controls:
1. **Pneumatic Cylinder (Up/Down)** via a Relay module on **Pin 1**.
2. **Pneumatic Air Valve (Open/Off)** via an RC Servo on **Pin 2** (130° = OFF, 70° = OPEN).

It runs on **Teensy 4.0** (or Teensy 4.1) over USB Serial (115200 baud) and interfaces with the 5-Bar Robot Digital Twin HMI, Teach Pendant, and Pen Writer.

---

## 1. Hardware Wiring

| Teensy 4.0 Pin | Actuator / Module Pin | Notes |
| :--- | :--- | :--- |
| **GND** | Relay GND & Servo GND | Common ground reference |
| **Vin (5V)** | Relay VCC & Servo VCC | 5V power (use external 5V supply if servo/relay draws >250mA) |
| **Pin 1** (Digital Output) | Relay Module **IN / Signal** | Cylinder Up/Down trigger (`RELAY_PIN`) |
| **Pin 2** (PWM Output) | Servo **Signal Wire** (Orange/White) | Valve positioner (`SERVO_PIN`) |
| **Pin 13** | Onboard LED | Visual indicator: Lights up when cylinder is **DOWN** |

### Valve Servo Positions:
* **130°**: Valve **OFF** (Closed / Air shut off)
* **70°**: Valve **OPEN** (Flow active)

### Relay Contacts to Pneumatic Solenoid Valve (if using solenoid for Up/Down):
* **COM (Common)**: Connect to `+12V` or `+24V` DC power supply (+).
* **NO (Normally Open)**: Connect to Solenoid Valve (+). *(Cylinder extends DOWN when relay activates)*.
* **Solenoid Valve (-)**: Connect to Power Supply GND (-).
* **Flyback Diode**: Place a `1N4007` diode in reverse bias across the solenoid coil terminals to eliminate inductive kickback.

> **Active-High vs Active-Low Relays:**
> Standard 5V relay modules are often **Active-LOW** (turn on when signal is `0V`). If your relay action is inverted, set `RELAY_ACTIVE_LOW` in `teensy_pneumatic_relay.ino`:
> ```cpp
> #define RELAY_ACTIVE_LOW  1   // Set to 1 for active-low relays, 0 for active-high
> ```

---

## 2. Uploading the Code to Teensy 4.0

1. **Install Arduino IDE** (v1.8.x or v2.x) from [arduino.cc](https://www.arduino.cc/).
2. **Install Teensyduino** support:
   * In Arduino IDE 2.x: Go to **Boards Manager** -> Search **Teensy** -> Click **Install**.
   * In Arduino IDE 1.8.x: Download and run the **Teensyduino** installer from [pjrc.com/teensy/td_download.html](https://www.pjrc.com/teensy/td_download.html).
3. Connect your **Teensy 4.0** via a micro-USB cable.
4. In Arduino IDE:
   * **Tools > Board > Teensyduino > Teensy 4.0** (or Teensy 4.1)
   * **Tools > Port**: Select the COM port corresponding to your Teensy.
   * **Tools > USB Type**: `Serial`
5. Open `teensy_pneumatic_relay.ino` and click **Upload** (Ctrl+U).

---

## 3. Serial Command Protocol (115200 Baud)

You can test the Teensy directly in the **Arduino Serial Monitor** (set baud to 115200, line ending `Newline`):

| Command | Action | Reply |
| :--- | :--- | :--- |
| `Z UP` or `UP` or `Z 1` or `PEN UP` | Raises cylinder (Relay OFF) & Closes valve (Servo 130°) | `OK: Z UP` |
| `Z DOWN` or `DOWN` or `Z 0` or `PEN DOWN` | Lowers cylinder (Relay ON) & Opens valve (Servo 70°) | `OK: Z DOWN` |
| `TOGGLE` | Inverts current cylinder & valve state | `OK: Z UP` or `OK: Z DOWN` |
| `VALVE OPEN` or `VALVE 70` or `VALVE ON` | Actuates Servo to 70° (Valve Open) | `OK: VALVE OPEN (70 DEG)` |
| `VALVE CLOSE` or `VALVE 130` or `VALVE OFF`| Actuates Servo to 130° (Valve Closed) | `OK: VALVE OFF (130 DEG)` |
| `VALVE TOGGLE` | Toggles valve between 70° and 130° | `OK: VALVE OPEN` / `OK: VALVE OFF` |
| `VALVE <angle>` or `SERVO <angle>` | Sets Servo to any angle (0 to 180°) | `OK: VALVE <angle> DEG` |
| `RELAY ON` / `RELAY OFF` | Manually turns relay ON or OFF | `OK: RELAY ON` / `OK: RELAY OFF` |
| `STATUS` or `?` | Queries current cylinder & valve state | `STATUS: Z UP \| VALVE: OFF (130 DEG)` |
| `PING` | Communication health check | `PONG: TEENSY40_Z_RELAY_VALVE` |
| `ESTOP` | Emergency stop: forces cylinder UP & Valve OFF | `OK: ESTOP (Z UP, VALVE OFF)` |

