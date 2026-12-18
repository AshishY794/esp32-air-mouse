# ESP32 Air Mouse: control your PC by tilting your hand

A Bluetooth mouse you move by tilting it in the air. An ESP32, an MPU6050 motion sensor and 2 buttons. No app, no USB dongle, and no extra libraries.

- Watch it: https://youtube.com/shorts/0KOzVdmudhc
- Full build guide: https://www.oledanimationmaker.com/blog/esp32-air-mouse-mpu6050-bluetooth.html
- Free OLED tools: https://www.oledanimationmaker.com

![ESP32 Air Mouse wiring diagram](circuit-diagram.png)

## Parts

- 1 x ESP32 dev board (ESP32-WROOM / DevKit)
- 1 x MPU6050 motion sensor module (GY-521)
- 2 x push buttons
- Breadboard and jumper wires

## Wiring

| From | To |
|---|---|
| MPU6050 VCC | ESP32 3V3 (use 3.3 V, not 5 V) |
| MPU6050 GND | ESP32 GND |
| MPU6050 SCL | GPIO 22 |
| MPU6050 SDA | GPIO 21 |
| Left button | GPIO 18 and GND |
| Right button | GPIO 19 and GND |

No resistors needed. The code uses the ESP32's internal pull-ups.

## Upload

1. Install the Arduino IDE.
2. In Boards Manager, install "esp32" by Espressif Systems (version 3.x).
3. Open `airmouse/airmouse.ino`.
4. Tools > Board > "ESP32 Dev Module", then pick your COM port.
5. Click Upload.

The first time it powers on, keep it still on a table for a few seconds so the sensor can calibrate.

## Pair

On your PC or phone, open Bluetooth settings, add a device and choose "ESP32 Air Mouse".

## Use

| Action | What it does |
|---|---|
| Tilt the device | Moves the cursor |
| Left button | Left click (hold and move to drag or draw) |
| Right button, quick tap | Right click |
| Right button, hold and tilt | Scrolls the page |

## Tuning

The settings are at the top of `airmouse.ino`:

- `SENSITIVITY` changes the cursor speed.
- `INVERT_X` / `INVERT_Y` flip a direction if it moves the wrong way.
- `SCROLL_SPEED` changes the scroll speed.

## Troubleshooting

- Cursor doesn't move: check the four sensor wires. Open the Serial Monitor at 115200 baud and send `d` for a status line. `mpu=0` means the sensor isn't detected.
- Cursor drifts: leave it still for one second. It recalibrates by itself whenever it rests.

## More from OLED Animator

- Website: https://www.oledanimationmaker.com
- Instagram: https://www.instagram.com/oled_animator
- YouTube: https://www.youtube.com/@oled_animator
- Threads: https://www.threads.net/@oled_animator
- Facebook: https://www.facebook.com/profile.php?id=61592347571337

Built one? Tag @oled_animator, I'd love to see it.
