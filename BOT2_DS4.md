# Bot 2 — DualShock 4

Use the **bot2_ds4** PlatformIO environment explicitly. The separate robot_bot2 target is still the phone build. This target uses a classic ESP32 with Bluetooth Classic. A USB-C connector alone does not identify the chip.

## Board checklist

| Connection | GPIO |
|---|---|
| BTS 1 left RPWM / LPWM / R_IS / L_IS | 14 / 27 / 33 / 32 |
| BTS 2 right RPWM / LPWM / R_IS / L_IS | 18 / 19 / 25 / 26 |
| MPU6050 SDA / SCL | 21 / 22 at 100 kHz, AD0 grounded |
| Relay IN | 13 reserved, high impedance, leave IN and solenoid disconnected |

Mount the MPU flat with Z up. The driver assumes left motor inversion and right motor normal. Verify these assumptions with wheels clear. L_IS and R_IS are configured as inputs only. Verify their voltage range is compatible with the ESP32 before connecting. No current limiting is implemented by this firmware.

## Install from the project root

With the robot unpowered, disconnect the battery and step-down supply from the ESP32. Use USB only for upload. Keep the relay disconnected. Check the detected chip and port before uploading. Replace COMx with the actual Bot 2 port.

~~~powershell
$pio = "$HOME\.platformio\penv\Scripts\platformio.exe"
& $pio device list
& $pio run -e bot2_ds4 -t upload --upload-port COMx
& $pio device monitor --port COMx --baud 115200
~~~

The application binary alone does not contain the bootloader or partition table. Use the PlatformIO upload command. Do not erase flash during ordinary upgrades because this removes saved pairing data.

## Pair once

1. Keep the robot still during gyro calibration. Turn off other nearby pads and hosts that might reconnect to this controller.
2. With the DS4 off and unplugged, hold SHARE and PS together until the light flashes rapidly. Wait for a blue light and the serial message DS4 connected.
3. Release the buttons and center the sticks. READY means a neutral input was received. Press PS alone to reconnect after a power cycle. A controller paired to another host may need pairing again.
4. To replace the pad, switch it off and send UNPAIR followed by Enter at 115200 baud. This deliberately clears the saved address and Bluetooth keys on this ESP32. Pair the new pad as in step 2.

## Controls

| Input | Behavior |
|---|---|
| Hold L1 | Enable drive. Release to stop. Center sticks and release triggers before enabling again. |
| Left stick Y | Forward / reverse |
| Right stick X | Pivot or steer |
| R2 | Raise forward power ceiling from 28% to 65% |
| Circle | Latch a stop. Disconnecting does not clear it. |
| Options | Clear the stop with L1 and R2 released and sticks centered |
| Triangle | Set the current heading to zero at rest |
| Square | Toggle heading hold at rest |
| PS | Bluetooth wake / reconnect |

The serial log shows command values L and R in thousandths of full PWM, not measured RPM. A missing input report for 350 ms stops drive and requires neutral before rearming.

## Localization and first checks

The heading estimate integrates the calibrated Z gyro. It is relative to startup or Triangle, wraps at 180 degrees, and drifts over time. The MPU alone cannot reliably measure field X/Y or absolute north. Steering releases heading hold. Returning to straight travel captures a new target. With yaw=NA the robot retains manual control.

First check with the motor supply disconnected. Rotate the chassis counterclockwise by hand and verify yaw increases. If it decreases, check mounting and gyroSign in src/ds4/main.cpp. Check Circle, Options and loss of controller input. Before powering motors, disconnect USB if the step-down will power the ESP32. Raise the wheels. Disable hold with Square, check forward direction on both wheels at low power and verify L1 release stops output. Correct invertLeft or invertRight if required. Enable hold only after the direction checks. Stop if correction turns the robot farther from the target.

## Implementation

The new drive logic and pairing entry point are in src/ds4. They share the existing BTS7960 and IMU drivers and board definitions. The reference checkout is [whysixmift/soccerbot](https://github.com/whysixmift/soccerbot/tree/ccc3fde7f01ab2127ae3a0b9ffdfc1a83fa1dfec). The host test is test/bot2_drive.cpp.
