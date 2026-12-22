// BLE central that connects to Amorelie Joy toys and forwards a vibration
// strength to all of them.
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define TOY_CONNECTOR_MAX_TOYS 4
#define TOY_BATTERY_UNKNOWN     0xFF

typedef struct {
    uint8_t address[6];
    uint16_t model;  // e.g. 0x4D02 for the Joy Move
    uint8_t battery; // charge in percent, TOY_BATTERY_UNKNOWN until the toy reported it
} toy_info_t;

/**
 * Start the BLE stack. Scanning starts on its own and keeps running as long
 * as no toy is connected, so toys are picked up whenever they are switched on.
 */
esp_err_t toy_connector_init(void);

/** Open a 20 s pairing window to connect additional toys. */
void toy_connector_start_scan(void);

/** Drop all connections (scanning restarts automatically). */
void toy_connector_disconnect_all(void);

bool toy_connector_is_scanning(void);

/** Fill `toys` with up to `max` connected toys, returns how many are connected. */
int toy_connector_get_toys(toy_info_t *toys, int max);

/**
 * Set the vibration strength (0-255) of all connected toys.
 *
 * Cheap to call often: only changes are transmitted and a new value is only
 * sent once the toy acknowledged the previous one, so the latest value wins.
 */
void toy_connector_vibrate(uint8_t strength);
