RezBt companion app
===================

Start RezBt.exe to control the devices that are connected to this RezBt dongle
from your PC. If several dongles are plugged in, pick one at the top.

  Manual   the Intensity slider sets the strength
  Sound    the vibration follows what the PC plays: everything, or a single
           application (needs Windows 10 version 2004 or later). It can
           react to the bass, to beats, to both, or to everything

Nothing happens until you press Start. Settings are stored in
%APPDATA%\RezBt\settings.ini; the app needs no installation.

Devices: switch the device on, the dongle picks it up by itself (LED stops
blinking). "Search for devices" opens a 20 second window to add more devices.

This drive is read-only. Plugged into a PlayStation 2 the dongle behaves as
the Trance Vibrator for Rez instead.

Command line (for scripts):
  RezBt.exe --list            show the dongle and its devices
  RezBt.exe --vibrate 0-100   vibrate for a second
  RezBt.exe --audio [app.exe] print sound levels for five seconds
  RezBt.exe --ps2             switch the dongle to Trance Vibrator mode
  RezBt.exe --bootloader      restart the dongle for a firmware update
