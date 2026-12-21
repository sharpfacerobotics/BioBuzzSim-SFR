# Axon MK2 Mac

This unofficial SwiftUI app runs locally on Apple silicon with macOS Tahoe. It uses the Mac’s HID interface. It needs no Windows runtime, separate driver or internet connection. The original Axon Software MK2 v1.1.2 executable and firmware files remain separate.

## Getting started

1. Open **Axon MK2 Mac.app** from the Robotics folder. The app reads the programmer and servo at launch. Click **Read** after reconnecting either device.
2. The upper status area shows the programmer and servo separately. **Live** updates the programmer measurements. The programmer can respond even if it cannot read the servo.
3. After a successful MAX MK2 read, **Save backup** writes the last settings read from the servo to a V4 .svp file. **Open .svp** stages editable fields from a matching model and firmware date. **Write** checks the connected unit again and verifies the result by reading it back.
4. In **Firmware**, the two mode buttons look for the original MAX MK2 .sfm files in ~/Robotics. **Browse** accepts those files elsewhere. Selection validates the image offline. Installation requires a matching live MAX MK2, signal output off, a different target mode and confirmation.

The app can turn off the signal. This may release a mechanism. It leaves the signal off. Use the physical programmer to resume standalone control following [Axon’s instructions](https://docs.axon-robotics.com/servos/programmer).

## Test status and limits

- Tested on macOS 26.6 with a Programmer MK2 over USB-C to USB-C. Identification, telemetry and disabling signal output worked. The programmer reported about 4.87 V. Servo detection returned 0xFA with no settings. This is the response byte, not a diagnosis of the cause.
- If that persists, check the top row and gray signal wire orientation with the USB connector facing away. Compare with a known working servo or with Axon’s Windows software. Axon’s guide specifies USB-A to USB-C for setup.
- Settings, reset and firmware writes are experimental. No physical settings or firmware writes were performed. The offline tests exercise simulated settings reads and writes, file validation, and both update sequences. They do not establish successful programming on hardware. Use the official tool for a critical update.
- This build focuses on MAX MK2. It omits the Windows app’s manual motion tests, programmer firmware upgrades and some advanced settings. Power and travel controls use raw programmer values. The firmware screen accepts only the two original files from this Robotics folder, identified by SHA-256.
- The app is locally ad-hoc signed and has no Apple notarization.

## Build and diagnostics

From this directory, use the macOS command line developer tools.

- `bash build.sh` creates the app in dist. An optional output directory can be supplied.
- `bash build.sh test` runs offline simulations using the two original .sfm files from ~/Robotics.
- `bash build.sh diagnose` runs the read-only USB diagnostic. Exit code 1 means a programmer or servo read failed. Close the app or disable Live first to avoid concurrent USB queries.
