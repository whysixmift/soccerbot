# Bot 1 • DualShock 4

Use **bot1_ds4** for the Micro USB robot without an IMU. It starts directly in manual mode. There is no Wi-Fi panel or sensor calibration in this firmware. The existing phone firmware is still available as **robot_bot1**.

| Driver | RPWM | LPWM | R_IS | L_IS |
|---|---:|---:|---:|---:|
| BTS 1 left | 18 | 5 | 26 | 25 |
| BTS 2 right | 27 | 32 | 23 | 19 |

GPIO 33 is reserved as a high-impedance input. Leave the unverified relay input and solenoid disconnected. A floating relay input does not guarantee an inactive relay. Confirm that the BTS sense outputs are compatible with 3.3 V inputs.

## Install and pair

1. Disconnect the battery and step-down from the ESP32 before powering it over USB. Connect only Bot 1. Verify the board before uploading because COM7 has been used for both robots.
2. In PlatformIO select **bot1_ds4** and Upload. Open the monitor at 115200 baud. Look for **BOT 1 DS4 | Manual drive | IMU disabled**.
3. Keep Bot 2 off. Turn the DS4 off, unplug it and hold SHARE and PS together until the light flashes rapidly. The first recognized DS4 is saved. The firmware requests steady blue on connection. Verify READY in serial if the light is ambiguous. Center both sticks with L1 and R2 released.
4. On later starts press PS once. For automatic reconnection use one dedicated controller per robot. To change controllers, power the old controller off and send UNPAIR followed by Enter to Bot 1 over serial.

## Drive

Hold L1 to drive. Use the left stick for forward and reverse and the right stick for turning. Push it farther for more speed. R2 progressively raises the forward and reverse PWM limit from 28% to 65%. Release L1 to stop. If the sticks were deflected, center them with L1 released before trying again. Circle latches a stop. Release L1 and R2, center the sticks, then press Options to reset. Input loss for 350 ms stops the outputs.

Check L and R command values with motor power disconnected. For the first powered test raise both wheels and keep clear. Check direction before using R2. The software assumes an inverted left channel and a normal right channel.

## Add a sensor later

Select **bot1_ds4_imu** after fitting the MPU at SDA 22, SCL 21, AD0 grounded, Z up. Keep still at startup. At rest with L1 released, Triangle zeroes the heading and Square toggles heading hold. This is relative yaw only. Neither target estimates field X/Y.

## Verify output with the battery disconnected

With the ESP32 on USB only, L1 held, LY near -508, RX centered and R2 released, expect L=277 R=277 after the ramp. LEDC(LP/RP)=0/283,283/0 means the ESP32 controller reports forward duty on GPIO18 and GPIO32. Release L1 to check that all four return to zero. These are PWM register values, not measured motor voltage or speed. The firmware cannot control the enable pins tied to 5 V before setup starts. Resolve any unexpected motion on power-up before a powered test.
