Rez BT

A recreation of the Playstation 2 (PS2) Trance Vibrator for the game Rez that connects via Bluetooth BLE to Amorelie Joy vibrators.

![grafik](https://github.com/user-attachments/assets/52550f91-dbe0-48b3-9552-bc67efa5f204)
![grafik](https://github.com/user-attachments/assets/09dcf29f-b90f-4467-a844-ee38471de083)


Implemented using esp-idf for the Waveshare ESP32-S3-Zero:
https://www.waveshare.com/esp32-s3-zero.htm

## Two USB modes

The dongle works out by itself what it is plugged into:

* **PlayStation 2** – it is the ASCII Trance Vibrator (`0B49:064F`) that Rez expects.
* **PC** – it becomes a *RezBt Controller* (`303A:4006`): a control interface for the companion app plus a small
  read-only drive that contains that app (`RezBt.exe`) – no installation, no driver.

It always starts as the Trance Vibrator. A PC gives itself away while it enumerates the device (it asks for USB 2.0
descriptors and loads a HID driver, a PS2 does neither); the dongle then reconnects in PC mode about half a second
later. Double-clicking the button switches the mode by hand, e.g. to use the old Trance Vibrator scripts in `tools/`
on a PC.

## Devices

Up to four Amorelie devices are connected at the same time and all get the same vibration. The dongle searches as long as none
is connected, so just switch the device on; it buzzes shortly when it is found. If a device is lost, the dongle
searches for a minute to pick it up again. The battery charge of each device is read and shown in the companion app.

## LED and button

| LED | Meaning |
| --- | --- |
| blinking | searching for devices |
| steady blue / turquoise | device connected, PS2 mode / PC mode |
| red, green | vibration strength / LED bits sent by the game |

The boot button:
* Press once to switch the game mode (the LED flashes 1-4 times):
  1. Direct: keeps the last received vibration strength (like the original device)
  2. Fade: ignores any "off" signal from the game and fades out the current vibration instead
  3. Slow pulse and 4. fast pulse: pulse without a game
* Double-click to switch between PS2 and PC mode by hand
* Long press to search for additional devices for 20 seconds

## Windows companion app

`RezBt.exe` on the dongle's drive controls the dongle. It is a single file of about 90 KB that needs no installation
and no driver; start it straight from the drive or copy it anywhere.

![RezBt companion app](docs/app.png)

**Dongle and devices**

* **Dongle** – a drop-down selects the dongle if several are plugged in. The choice is remembered.
* **Devices** – the devices connected to that dongle with their battery charge, e.g. `Joy Move 97 %`. All of them
  get the same vibration.
* **Search for devices** opens a 20 second window to add another device, **Disconnect devices** drops all of them.

**Vibration**

* **Manual** – the Intensity slider sets the strength.
* **Follow sound** – the vibration follows what the PC plays.
  * **Sound source** – all system sound, or a single application (Windows 10 version 2004 or later). The list
    refreshes by itself, so a program started later shows up within a couple of seconds.
  * **React to** – *Bass* (the low frequencies only), *Beats* (short pulses on drum hits), *Bass + beats*, or
    *Everything* (the overall loudness).

| Slider | Effect |
| --- | --- |
| Intensity | upper limit of the vibration strength |
| Sensitivity | gain on the sound level, x 0.25 to x 4; raise it for quiet sources |
| Smoothing | how quickly the vibration follows the sound; low is snappy, high is soft |
| Minimum | strength that is kept while sound is playing, so quiet passages do not drop out |

The Output bar shows what is sent to the devices. Nothing vibrates until *Start* is pressed, and the dongle stops by
itself within two seconds if the app is closed, crashes or the PC goes to sleep.

Settings, the chosen dongle, the window position and the known devices are kept in `%APPDATA%\RezBt\settings.ini`.

**Command line**, for scripts:

| Command | Effect |
| --- | --- |
| `RezBt.exe --list` | show the dongle, its firmware version and its devices |
| `RezBt.exe --vibrate 0-100` | vibrate for a second |
| `RezBt.exe --scan` | search for additional devices |
| `RezBt.exe --audio [app.exe]` | print sound levels for five seconds |
| `RezBt.exe --ps2` | switch the dongle to Trance Vibrator mode |
| `RezBt.exe --bootloader` | restart the dongle for a firmware update |

## Building

Everything needed (ESP-IDF 5.5.2, compilers, Python) is downloaded into the git-ignored `.buildtools/` folder; only
git has to be installed.

```
powershell -ExecutionPolicy Bypass -File tools\setup.ps1      # once, about 3 GB
powershell -ExecutionPolicy Bypass -File tools\build.ps1      # Windows app, then firmware + drive image
powershell -ExecutionPolicy Bypass -File tools\flash.ps1 -Port COMx
```

The board has no USB-serial chip. To flash it, hold BOOT while plugging it in, or run `RezBt.exe --bootloader` while
it is in PC mode; a serial port appears. Re-plug it afterwards.

| Folder | Content |
| --- | --- |
| `main/` | firmware: game modes and button (`main.c`), both USB personalities (`usb_device.c`), LED |
| `components/toy_connector/` | BLE connection to the devices |
| `pcapp/` | Windows companion app (plain C, Win32) |
| `docs/` | screenshot for this readme |
| `tools/` | build scripts, drive image generator, legacy Trance Vibrator test scripts |

The STL folder contains a 3d printable case for the device that exposes the LED and allows pressing the boot button.

The implementation currently supports the following amorelie devices:
* 0x4D02 Amorelie Joy Move
* 0x4D05 Amorelie Joy Cha-Cha
* 0x4D06 Amorelie Joy Boogie
* 0x4D01 Amorelie Joy Shimmer
* 0x4D03 Amorelie Joy Grow
* 0x4D04 Amorelie Joy Shuffle
* 0x4D07 Amorelie Joy Salsa

![grafik](https://github.com/user-attachments/assets/5004fa70-69af-4b4b-9b45-9fe71b7b7a72)

Based off the ground work of https://github.com/retromaniak/ESPREZ
