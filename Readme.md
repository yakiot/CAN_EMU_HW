# CAN ECU Emulator

An open-source CAN ECU emulator firmware supporting **SAE J1939 (heavy vehicles)** and **ISO 15765-4 CAN-based OBD-II (passenger vehicles)**.

Use it on an isolated bench CAN network to test CAN readers, telemetry firmware, and diagnostic applications without a vehicle. It implements a subset of each protocol, not a complete vehicle ECU.

## Hardware spec

| Component | Specification |
| --- | --- |
| Microcontroller | ESP32 development board; current PlatformIO target: `esp32dev` |
| CAN controller | ESP32 integrated TWAI controller, Classical CAN |
| CAN transceiver | External SN65HVD230, as configured in the firmware |
| Logic level | 3.3 V |
| Host interface | USB serial, 115200 baud, 8 data bits, no parity, 1 stop bit |
| J1939 mode | 250 kbit/s, extended 29-bit identifiers |
| Passenger OBD-II mode | 500 kbit/s, standard 11-bit identifiers |
| Firmware | C++ with Arduino framework and ESP32-TWAI-CAN |

A CAN transceiver is required: ESP32 GPIO pins must not connect directly to CANH/CANL. Power the development board through its supported input and the transceiver according to the actual module's supply requirements. Do not apply vehicle battery voltage directly to either board.

## Wiring

Default pins are defined in `src/main.cpp`:

| ESP32 | SN65HVD230 module |
| --- | --- |
| GPIO5 — CAN TX | TXD / D — transmit input |
| GPIO4 — CAN RX | RXD / R — receive output |
| 3.3 V | VCC, for a 3.3 V SN65HVD230 module |
| GND | GND |

### Optional Serial2 debug connection

Diagnostic logs are mirrored to Serial2 at **115200 baud, 8N1**:

| ESP32 | 3.3 V USB-UART adapter |
| --- | --- |
| GPIO17 — DEBUG_TX_PIN | RX |
| GPIO16 — DEBUG_RX_PIN | TX (optional; not needed for logs) |
| GND | GND |

For output-only logging, connect GPIO17 and GND only. Use 3.3 V UART logic,
not RS-232 or 5 V levels. Check that GPIO16/17 are available on your module;
some ESP32 modules reserve these pins for PSRAM. USB serial remains the app
command interface; Serial2 does not accept commands. ENABLE_DEBUG controls
diagnostics on both outputs; CAN initialization errors remain visible on both.

Connect the transceiver to the other CAN node:

```text
Computer / can_emu app
        |
     USB serial
        |
ESP32 + CAN transceiver          CAN reader / second CAN node
        CANH ------------------ CANH
        CANL ------------------ CANL
        GND ------------------- GND / reference ground
```

- Connect TX to TXD and RX to RXD; these signals are not crossed like a UART connection.
- Use a twisted pair for CANH/CANL and keep bench wiring short.
- Fit a 120 ohm termination resistor across CANH/CANL at each end of the bus. Account for any terminators already fitted to the modules.
- With the entire bus unpowered, two 120 ohm terminators in parallel should measure approximately 60 ohms across CANH/CANL.
- Configure the transceiver for normal operation according to its module design.
- Both nodes must use the same CAN bitrate. A second active CAN node is needed to acknowledge transmitted frames; a listen-only node does not acknowledge.

## How to build app

### ESP32 firmware

Install PlatformIO Core or the PlatformIO IDE extension. Connect the ESP32 using a USB data cable and run these commands from this repository.

**J1939 — heavy vehicles:**

```sh
pio run -e heavy_duty_j1939
pio run -e heavy_duty_j1939 -t upload
```

**ISO 15765-4 OBD-II — passenger vehicles:**

```sh
pio run -e passenger_obd2
pio run -e passenger_obd2 -t upload
```

**Serial monitor:**

```sh
pio device list
pio device monitor -b 115200
```

If more than one serial device is connected, select the appropriate port using PlatformIO's upload/monitor port options. The default build environment is `heavy_duty_j1939`; only one protocol runs at a time.

Set `ENABLE_DEBUG` in `src/constant.h` to enable or disable diagnostic output, then rebuild and upload. Device identification, command replies, and CAN initialization errors remain visible when debugging is disabled.

### Flutter companion application

The companion app is the separate sibling project `../can_emu`. It controls this firmware over USB serial, not BLE.

Requirements: Flutter with Dart compatible with the companion app's `pubspec.yaml` (currently Dart `^3.11.0`), the platform's Flutter desktop toolchain, and CocoaPods for macOS.

From the companion project's directory:

```sh
flutter pub get
```

Run or build for your host platform:

| Platform | Run | Release build |
| --- | --- | --- |
| macOS | `flutter run -d macos` | `flutter build macos` |
| Linux | `flutter run -d linux` | `flutter build linux` |
| Windows | `flutter run -d windows` | `flutter build windows` |

Linux/Windows require their respective desktop build tools and any serial backend prerequisites. These commands describe the supported desktop workflow; they do not imply hardware verification on every platform.

In the app, select the device name `ECUEMU` or specify a serial port, then connect. Close other serial monitors before opening the same port in the app.

- **Main:** engine start/stop, RPM, speed, fuel level, keyswitch voltage, and accumulated totals.
- **Settings:** VIN, starting engine hours/distance, device name, and serial port.
- Starting the engine sets voltage to 14 V; stopping restores 12.6 V. Stopping is disabled while speed is above zero.
- For the complete J1939 telemetry path, configure the receiving firmware, such as Peko, for J1939 at 250 kbit/s too.

## Supported device

### Hardware and clients

| Device / client | Support |
| --- | --- |
| ESP32 development board matching `esp32dev` | Current firmware build target |
| SN65HVD230 CAN transceiver module | Current wiring configuration |
| Other ESP32 variants or CAN transceivers | May require board, pin, power, and USB configuration changes; not verified here |
| `can_emu` Flutter desktop application | USB serial control using newline-terminated commands |
| Peko CAN reader | Compatible protocol selection and bitrate required; J1939 telemetry can be relayed through Peko BLE |
| Other CAN readers / diagnostic testers | Must support the implemented bitrate, identifiers, and services below |

This is a bench emulator, not a claim of compatibility with every truck or passenger car. It does not implement CAN FD, legacy K-line/J1850 OBD-II, or all manufacturer-specific diagnostics.

### Implemented signals

| Signal | J1939 | Passenger OBD-II |
| --- | --- | --- |
| Engine RPM | PGN 61444 / EEC1 | Mode 01 PID 0C |
| Vehicle speed | PGN 65265 / CCVS1 | Mode 01 PID 0D |
| Full VIN | PGN 65260 via global BAM/DT | Mode 09 PID 02 via ISO-TP |
| Fuel level | PGN 65276 / FEFC | Not implemented |
| Keyswitch voltage | PGN 65271 / FEF7 | Not implemented |
| Odometer | PGN 65217 / FEC1 | Not implemented |
| Engine hours | PGN 65253 / FEE5 | Not implemented |

J1939 broadcasts periodically. OBD-II responds to requests on `0x7DF` or `0x7E0`, using response ID `0x7E8`; it also implements supported-PID discovery for the listed signals. Auxiliary USB commands do not add OBD-II PID support.

### USB command reference

Commands are ASCII and end with a newline:

| Command | Meaning |
| --- | --- |
| `WHO` | Return `ID=ECUEMU` |
| `STATUS` | Return current emulator values |
| `RPM:1500` | Set RPM, clamped to 0–8000 |
| `SPD:60` | Set speed in km/h, clamped to 0–250 |
| `VIN:1XPWD40X1ED215307` | Set a 17-character uppercase VIN, excluding I/O/Q |
| `FUEL:50` | Set fuel level, 0–100% |
| `KEYV:12.6` | Set keyswitch voltage, 0–60 V |
| `ODO:12345` | Set odometer, 0–20,000,000 km |
| `HOURS:150` | Set engine hours, 0–200,000,000 h |
| `STOP` | Zero RPM/speed; retain auxiliary values |

The companion app manages accumulated totals and engine-linked voltage; the firmware retains the latest commanded values. Direct `STOP` over serial does not reset voltage by itself.

## License

MIT License. See [LICENSE](LICENSE).

For protocol details and verification notes, see [docs/design.md](docs/design.md). Build commands above are instructions, not a statement that builds or hardware tests have been executed for this documentation change.
