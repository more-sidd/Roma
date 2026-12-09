// Optional. Copy this file to config.h to change the settings below.
// config.h is gitignored so your credentials never leave the laptop.
// Without config.h the board streams over USB only, at VGA.
#pragma once

// 0 = USB only (the picture goes down the USB cable to arm_ui.py).
// 1 = also serve over Wi-Fi. The ESP32 only joins 2.4 GHz networks.
#define CAM_WIFI 0
#define WIFI_SSID "your-network"
#define WIFI_PASS "your-password"

// Shows up as http://roma-cam.local/ and in the arm panel.
#define CAM_HOSTNAME "roma-cam"

// Starting frame size. Bigger = more detail, fewer frames per second.
//   FRAMESIZE_QVGA  320x240   fastest
//   FRAMESIZE_VGA   640x480   good default for a wrist camera
//   FRAMESIZE_SVGA  800x600
//   FRAMESIZE_HD    1280x720  needs PSRAM, slow over Wi-Fi
#define CAM_FRAMESIZE FRAMESIZE_VGA

// JPEG quality: 10 (best) to 63 (worst). 12 is a good balance.
#define CAM_QUALITY 12

// The camera hangs off the wrist, so the picture is often upside down.
// Flip these to 1 once you have mounted it and seen which way is up.
#define CAM_VFLIP 0
#define CAM_HMIRROR 0
