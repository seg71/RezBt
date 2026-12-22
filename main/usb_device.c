// USB device with two personalities:
//
//  PS2 mode  The ASCII Trance Vibrator that Rez expects (0B49:064F).
//  PC mode   A composite device: a vendor HID interface to control the toys
//            and a read-only drive that carries the Windows companion app.
//
// The device always starts in PS2 mode and watches how the host enumerates
// it. A PC gives itself away by requests a PS2 never sends (see
// note_pc_host()); the device then drops off the bus and comes back in PC mode.

#include <string.h>
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_partition.h"
#include "esp_private/usb_phy.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "soc/rtc_cntl_reg.h"
#include "tusb.h"

#include "rezbt.h"
#include "toy_connector.h"

static const char *TAG = "usb";

#define PS2_VID 0x0B49 // ASCII Corporation
#define PS2_PID 0x064F // Trance Vibrator
#define PC_VID  0x303A // Espressif
#define PC_PID  0x4006 // TinyUSB MSC + HID composite

// Protocol of the PC mode HID interface, shared with pcapp/protocol.h
#define HID_USAGE_PAGE_REZBT 0xFF52
#define REPORT_ID_COMMAND    1 // output: [command, arg0, arg1, ...]
#define REPORT_ID_STATUS     2 // feature: see fill_status()
#define COMMAND_REPORT_SIZE  7
#define STATUS_REPORT_SIZE   47
#define PROTOCOL_VERSION     1

enum {
    CMD_VIBRATE = 1,        // arg0 = strength 0-255, arg1 = LED bits
    CMD_SCAN = 2,           // open the pairing window
    CMD_DISCONNECT = 3,     // drop all toys
    CMD_GAME_MODE = 4,      // arg0 = game_mode_t
    CMD_BOOTLOADER = 5,     // arg0 = 0xB0, arg1 = 0x07: restart into the ROM download mode
    CMD_USB_MODE = 6,       // arg0 = usb_mode_t
};

#define MSC_BLOCK_SIZE     512
#define SWITCH_SETTLE_MS   300
#define SWITCH_OFF_BUS_MS  400

static usb_mode_t s_mode = USB_MODE_PS2;
static bool s_auto_detect = true;
static volatile bool s_pc_host_seen;
static volatile bool s_bootloader_requested;
static volatile int s_requested_mode = -1;
static volatile TickType_t s_event_tick;
static volatile TickType_t s_command_tick;

static const esp_partition_t *s_storage;
static uint32_t s_storage_blocks;
static char s_serial[13];

/* ---- descriptors ---- */

static const tusb_desc_device_t s_device_ps2 = {
    .bLength = sizeof(tusb_desc_device_t),
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200, // the original is USB 1.1, but only 2.0 works with the ESP32-S3
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = PS2_VID,
    .idProduct = PS2_PID,
    .bcdDevice = 0x0100,
    .iManufacturer = 1,
    .iProduct = 2,
    .iSerialNumber = 3,
    .bNumConfigurations = 1,
};

static const tusb_desc_device_t s_device_pc = {
    .bLength = sizeof(tusb_desc_device_t),
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = PC_VID,
    .idProduct = PC_PID,
    .bcdDevice = (FW_VERSION_MAJOR << 8) | FW_VERSION_MINOR,
    .iManufacturer = 1,
    .iProduct = 2,
    .iSerialNumber = 3,
    .bNumConfigurations = 1,
};

static const uint8_t s_hid_report_ps2[] = {TUD_HID_REPORT_DESC_GENERIC_INOUT(8)};

static const uint8_t s_hid_report_pc[] = {
    0x06, U16_TO_U8S_LE(HID_USAGE_PAGE_REZBT), // Usage Page (vendor)
    0x09, 0x01,                                // Usage 1
    0xA1, 0x01,                                // Collection (Application)
    0x15, 0x00,                                //   Logical Minimum 0
    0x26, 0xFF, 0x00,                          //   Logical Maximum 255
    0x75, 0x08,                                //   Report Size 8
    0x85, REPORT_ID_COMMAND,
    0x09, 0x02,
    0x95, COMMAND_REPORT_SIZE,
    0x91, 0x02,                                //   Output
    0x85, REPORT_ID_STATUS,
    0x09, 0x03,
    0x95, STATUS_REPORT_SIZE,
    0xB1, 0x02,                                //   Feature
    0xC0,
};

static const uint8_t s_config_ps2[] = {
    TUD_CONFIG_DESCRIPTOR(1, 1, 0, TUD_CONFIG_DESC_LEN + TUD_HID_DESC_LEN, 0, 98),
    TUD_HID_DESCRIPTOR(0, 4, false, sizeof(s_hid_report_ps2), 0x81, 8, 10),
};

static const uint8_t s_config_pc[] = {
    TUD_CONFIG_DESCRIPTOR(1, 2, 0, TUD_CONFIG_DESC_LEN + TUD_HID_DESC_LEN + TUD_MSC_DESC_LEN, 0, 100),
    TUD_HID_DESCRIPTOR(0, 4, false, sizeof(s_hid_report_pc), 0x81, 64, 10),
    TUD_MSC_DESCRIPTOR(1, 5, 0x02, 0x82, 64),
};

static const char *const s_strings_ps2[] = {NULL, "ASCII CORPORATION", "ASCII Vib", "123456", "Drmn4ea Tech"};
static const char *const s_strings_pc[] = {NULL, "RezBt", "RezBt Controller", s_serial, "RezBt Control", "RezBt Drive"};

// A PS2 neither knows USB 2.0 descriptors nor does it load a HID driver for
// this device, so any of these requests means "this is a computer".
static void note_pc_host(const char *reason)
{
    if (s_mode == USB_MODE_PS2 && s_auto_detect && !s_pc_host_seen) {
        ESP_LOGI(TAG, "PC host detected (%s)", reason);
        s_event_tick = xTaskGetTickCount();
        s_pc_host_seen = true;
    }
}

uint8_t const *tud_descriptor_device_cb(void)
{
    return (uint8_t const *)(s_mode == USB_MODE_PC ? &s_device_pc : &s_device_ps2);
}

uint8_t const *tud_descriptor_configuration_cb(uint8_t index)
{
    return s_mode == USB_MODE_PC ? s_config_pc : s_config_ps2;
}

uint8_t const *tud_descriptor_device_qualifier_cb(void)
{
    note_pc_host("device qualifier");
    return NULL; // full speed only: stall
}

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid)
{
    static uint16_t desc[32];
    const char *const *strings = s_mode == USB_MODE_PC ? s_strings_pc : s_strings_ps2;
    size_t count = s_mode == USB_MODE_PC ? TU_ARRAY_SIZE(s_strings_pc) : TU_ARRAY_SIZE(s_strings_ps2);
    size_t len = 0;

    if (index == 0xEE) {
        note_pc_host("Microsoft OS descriptor");
        return NULL;
    }
    if (index == 0) {
        desc[1] = 0x0409; // English (US)
        len = 1;
    } else if (index < count) {
        for (const char *s = strings[index]; *s && len < TU_ARRAY_SIZE(desc) - 1; s++) {
            desc[1 + len++] = (uint8_t)*s;
        }
    } else {
        return NULL;
    }
    desc[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2 * len + 2));
    return desc;
}

/* ---- HID ---- */

uint8_t const *tud_hid_descriptor_report_cb(uint8_t instance)
{
    if (s_mode == USB_MODE_PC) {
        return s_hid_report_pc;
    }
    note_pc_host("HID driver");
    return s_hid_report_ps2;
}

// Trance Vibrator command: strength in the low byte of wValue, LEDs in the
// low bits of wIndex.
static void trance_command(uint16_t value, uint16_t index)
{
    s_command_tick = xTaskGetTickCount();
    rez_host_command(value & 0xFF, (index & 0x0F) <= 7 ? index & 0x07 : 0);
}

static void pc_command(const uint8_t *data, uint16_t len)
{
    uint8_t arg0 = len > 1 ? data[1] : 0;
    uint8_t arg1 = len > 2 ? data[2] : 0;

    switch (data[0]) {
    case CMD_VIBRATE:
        s_command_tick = xTaskGetTickCount();
        rez_host_command(arg0, arg1);
        break;
    case CMD_SCAN:
        toy_connector_start_scan();
        break;
    case CMD_DISCONNECT:
        toy_connector_disconnect_all();
        break;
    case CMD_GAME_MODE:
        if (arg0 < GAME_MODE_COUNT) {
            rez_set_game_mode((game_mode_t)arg0);
        }
        break;
    case CMD_BOOTLOADER:
        if (arg0 == 0xB0 && arg1 == 0x07) {
            s_bootloader_requested = true;
        }
        break;
    case CMD_USB_MODE:
        if (arg0 <= USB_MODE_PC) {
            s_requested_mode = arg0;
        }
        break;
    default:
        break;
    }
}

static uint16_t fill_status(uint8_t *buffer, uint16_t max)
{
    uint8_t status[STATUS_REPORT_SIZE] = {0};
    toy_info_t toys[TOY_CONNECTOR_MAX_TOYS];
    int count = toy_connector_get_toys(toys, TOY_CONNECTOR_MAX_TOYS);

    status[0] = PROTOCOL_VERSION;
    status[1] = FW_VERSION_MAJOR;
    status[2] = FW_VERSION_MINOR;
    status[3] = s_mode;
    status[4] = rez_game_mode();
    status[5] = toy_connector_is_scanning() ? 1 : 0;
    status[6] = rez_output_speed();
    status[7] = rez_led_value();
    status[8] = (uint8_t)count;
    for (int i = 0; i < count && i < TOY_CONNECTOR_MAX_TOYS; i++) {
        uint8_t *entry = &status[9 + i * 8];
        memcpy(entry, toys[i].address, 6);
        entry[6] = toys[i].model >> 8;
        entry[7] = toys[i].model & 0xFF;
        status[41 + i] = toys[i].battery; // percent, 0xFF = unknown
    }
    uint16_t len = TU_MIN(max, sizeof(status));
    memcpy(buffer, status, len);
    return len;
}

void tud_hid_set_report_cb(uint8_t instance, uint8_t report_id, hid_report_type_t report_type, uint8_t const *buffer,
                           uint16_t bufsize)
{
    if (s_mode == USB_MODE_PC) {
        if (report_id == REPORT_ID_COMMAND && bufsize >= 1) {
            pc_command(buffer, bufsize);
        }
    } else if (bufsize >= 4) {
        trance_command(buffer[0] | (buffer[1] << 8), buffer[2] | (buffer[3] << 8));
    }
}

uint16_t tud_hid_get_report_cb(uint8_t instance, uint8_t report_id, hid_report_type_t report_type, uint8_t *buffer,
                               uint16_t reqlen)
{
    if (s_mode == USB_MODE_PC && report_id == REPORT_ID_STATUS) {
        return fill_status(buffer, reqlen);
    }
    memset(buffer, 0, reqlen);
    return reqlen;
}

// The game (and the classic PC tools) talk to the Trance Vibrator with a
// vendor request without data stage. Accepted in both modes.
bool tud_vendor_control_xfer_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const *request)
{
    if (request->bmRequestType_bit.direction != TUSB_DIR_OUT || request->bRequest != 0x00) {
        return false;
    }
    if (stage == CONTROL_STAGE_SETUP) {
        trance_command(request->wValue, request->wIndex);
        return tud_control_xfer(rhport, request, NULL, 0); // no data stage, exactly like the original firmware
    }
    return true;
}

/* ---- read-only drive ---- */

static void storage_open(void)
{
    uint8_t boot[MSC_BLOCK_SIZE];

    s_storage = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_FAT, "storage");
    if (!s_storage || esp_partition_read(s_storage, 0, boot, sizeof(boot)) != ESP_OK) {
        return;
    }
    // The image is usually smaller than the partition: take its size from the FAT boot sector.
    uint32_t sectors = boot[19] | (boot[20] << 8);
    if (sectors == 0) {
        sectors = boot[32] | (boot[33] << 8) | (boot[34] << 16) | ((uint32_t)boot[35] << 24);
    }
    bool valid = boot[510] == 0x55 && boot[511] == 0xAA && (boot[11] | (boot[12] << 8)) == MSC_BLOCK_SIZE &&
                 sectors > 0 && sectors <= s_storage->size / MSC_BLOCK_SIZE;
    if (valid) {
        s_storage_blocks = sectors;
    } else {
        ESP_LOGW(TAG, "No drive image flashed, the drive will show up empty");
    }
}

void tud_msc_inquiry_cb(uint8_t lun, uint8_t vendor_id[8], uint8_t product_id[16], uint8_t product_rev[4])
{
    memcpy(vendor_id, "RezBt   ", 8);
    memcpy(product_id, "Companion App   ", 16);
    memcpy(product_rev, "2.0 ", 4);
}

bool tud_msc_test_unit_ready_cb(uint8_t lun)
{
    if (s_storage_blocks == 0) {
        tud_msc_set_sense(lun, SCSI_SENSE_NOT_READY, 0x3A, 0x00); // medium not present
        return false;
    }
    return true;
}

void tud_msc_capacity_cb(uint8_t lun, uint32_t *block_count, uint16_t *block_size)
{
    *block_count = s_storage_blocks;
    *block_size = MSC_BLOCK_SIZE;
}

bool tud_msc_start_stop_cb(uint8_t lun, uint8_t power_condition, bool start, bool load_eject)
{
    return true;
}

bool tud_msc_is_writable_cb(uint8_t lun)
{
    return false;
}

int32_t tud_msc_read10_cb(uint8_t lun, uint32_t lba, uint32_t offset, void *buffer, uint32_t bufsize)
{
    uint64_t position = (uint64_t)lba * MSC_BLOCK_SIZE + offset;
    if (position + bufsize > (uint64_t)s_storage_blocks * MSC_BLOCK_SIZE ||
        esp_partition_read(s_storage, (size_t)position, buffer, bufsize) != ESP_OK) {
        return -1;
    }
    return (int32_t)bufsize;
}

int32_t tud_msc_write10_cb(uint8_t lun, uint32_t lba, uint32_t offset, uint8_t *buffer, uint32_t bufsize)
{
    tud_msc_set_sense(lun, SCSI_SENSE_DATA_PROTECT, 0x27, 0x00); // write protected
    return -1;
}

int32_t tud_msc_scsi_cb(uint8_t lun, uint8_t const scsi_cmd[16], void *buffer, uint16_t bufsize)
{
    if (scsi_cmd[0] == SCSI_CMD_PREVENT_ALLOW_MEDIUM_REMOVAL) {
        return 0;
    }
    tud_msc_set_sense(lun, SCSI_SENSE_ILLEGAL_REQUEST, 0x20, 0x00); // invalid command
    return -1;
}

/* ---- lifecycle ---- */

static void usb_task(void *arg)
{
    while (1) {
        tud_task();
    }
}

static void switch_mode(usb_mode_t mode)
{
    ESP_LOGI(TAG, "Switching to %s mode", mode == USB_MODE_PC ? "PC" : "PS2");
    tud_disconnect();
    vTaskDelay(pdMS_TO_TICKS(SWITCH_OFF_BUS_MS));
    s_mode = mode;
    s_pc_host_seen = false;
    rez_host_command(0, 0);
    tud_connect();
}

void usb_device_start(void)
{
    uint8_t mac[6] = {0};
    esp_efuse_mac_get_default(mac);
    snprintf(s_serial, sizeof(s_serial), "%02X%02X%02X%02X%02X%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    storage_open();

    usb_phy_config_t phy_config = {
        .controller = USB_PHY_CTRL_OTG,
        .target = USB_PHY_TARGET_INT,
        .otg_mode = USB_OTG_MODE_DEVICE,
        .otg_speed = USB_PHY_SPEED_FULL,
    };
    usb_phy_handle_t phy;
    ESP_ERROR_CHECK(usb_new_phy(&phy_config, &phy));
    if (!tusb_init()) {
        ESP_LOGE(TAG, "TinyUSB init failed");
        abort();
    }
    xTaskCreate(usb_task, "usb", 4096, NULL, 5, NULL);
}

void usb_device_poll(void)
{
    TickType_t now = xTaskGetTickCount();

    if (s_bootloader_requested) {
        ESP_LOGI(TAG, "Restarting into the bootloader");
        tud_disconnect();
        vTaskDelay(pdMS_TO_TICKS(SWITCH_OFF_BUS_MS));
        // The pin routing survives a restart: hand the USB pins back to the
        // USB-Serial-JTAG unit, which is what the ROM bootloader talks through.
        CLEAR_PERI_REG_MASK(RTC_CNTL_USB_CONF_REG, RTC_CNTL_SW_HW_USB_PHY_SEL | RTC_CNTL_SW_USB_PHY_SEL);
        REG_WRITE(RTC_CNTL_OPTION1_REG, RTC_CNTL_FORCE_DOWNLOAD_BOOT);
        esp_restart();
    }
    if (s_requested_mode >= 0) {
        usb_mode_t mode = (usb_mode_t)s_requested_mode;
        s_requested_mode = -1;
        usb_device_set_mode(mode);
    }
    // Let the host finish what it is doing before pulling the plug.
    if (s_pc_host_seen && now - s_event_tick > pdMS_TO_TICKS(SWITCH_SETTLE_MS)) {
        switch_mode(USB_MODE_PC);
    }
}

usb_mode_t usb_device_mode(void)
{
    return s_mode;
}

void usb_device_set_mode(usb_mode_t mode)
{
    s_auto_detect = false;
    if (mode != s_mode) {
        switch_mode(mode);
    }
}

uint32_t usb_device_ms_since_command(void)
{
    return pdTICKS_TO_MS(xTaskGetTickCount() - s_command_tick);
}
