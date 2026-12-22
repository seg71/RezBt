// TinyUSB configuration. The stack is used directly (without esp_tinyusb)
// because the device swaps its descriptors at runtime, see usb_device.c.
#pragma once

#define CFG_TUSB_RHPORT0_MODE (OPT_MODE_DEVICE | OPT_MODE_FULL_SPEED)
#define CFG_TUSB_OS OPT_OS_FREERTOS
#define CFG_TUSB_DEBUG 0
#define CFG_TUSB_MEM_ALIGN TU_ATTR_ALIGNED(4)

#define CFG_TUD_DWC2_SLAVE_ENABLE 1
#define CFG_TUD_ENDPOINT0_SIZE 64

#define CFG_TUD_HID 1
#define CFG_TUD_MSC 1
#define CFG_TUD_CDC 0
#define CFG_TUD_MIDI 0
#define CFG_TUD_VENDOR 0

#define CFG_TUD_HID_EP_BUFSIZE 64
#define CFG_TUD_MSC_EP_BUFSIZE 4096
