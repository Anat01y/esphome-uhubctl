/*
 * Minimal USB host for hub control on ESP32-S3 (USB OTG, Full Speed).
 *
 * Runs directly on the ESP-IDF HCD layer instead of the USB Host Library, so that
 * any number of hubs (e.g. the 4-5 chips inside a 16-port hub) can be reached
 * through a single host channel: one control pipe is re-targeted to each device
 * address in turn. Hub interrupt endpoints are not used; port changes are found
 * by polling GET_STATUS.
 *
 * Every device found is enumerated (address, descriptors, strings) so that it can
 * be shown next to its port, as uhubctl does. Hubs are configured and their ports
 * powered. Low-speed devices behind a hub are detected but not enumerated.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "usb/usb_types_stack.h"

#ifdef __cplusplus
extern "C" {
#endif

#define UHUB_MAX_PORTS          14
#define UHUB_MAX_DEVS           32

/* wHubCharacteristics: Logical Power Switching Mode (USB 2.0 Table 11-13) */
#define UHUB_LPSM_GANGED        0
#define UHUB_LPSM_PPPS          1
#define UHUB_LPSM_NONE          2

/* wPortStatus bits (USB 2.0 Table 11-21) */
#define USB_PORT_STAT_CONNECTION    0x0001
#define USB_PORT_STAT_ENABLE        0x0002
#define USB_PORT_STAT_SUSPEND       0x0004
#define USB_PORT_STAT_OVERCURRENT   0x0008
#define USB_PORT_STAT_RESET         0x0010
#define USB_PORT_STAT_L1            0x0020
#define USB_PORT_STAT_POWER         0x0100
#define USB_PORT_STAT_LOW_SPEED     0x0200
#define USB_PORT_STAT_HIGH_SPEED    0x0400
#define USB_PORT_STAT_TEST          0x0800
#define USB_PORT_STAT_INDICATOR     0x1000

typedef struct {
    uint8_t     addr;               /* USB address; identifies the device while it is attached */
    uint8_t     parent_addr;        /* 0 if attached to the ESP32-S3 root port */
    uint8_t     parent_port;
    int         level;              /* uhubctl location level: "1-1" is 2, "1-1.3" is 3 */
    char        location[32];       /* uhubctl location of this device, e.g. "1-1.3" */
    usb_speed_t speed;
    bool        is_hub;
    uint16_t    vid;
    uint16_t    pid;
    uint16_t    bcd_usb;
    int         nports;             /* hubs only */
    int         lpsm;               /* hubs only, UHUB_LPSM_* (1-port ganged reported as PPPS) */
    uint16_t    pwr_on_2_good_ms;   /* hubs only */
    char        vendor[16];         /* "vvvv:pppp" */
    char        manufacturer[64];
    char        product[64];
    char        serial[64];
    char        description[320];   /* uhubctl-style description */
} uhub_dev_t;

/* Set up the USB PHY, the host controller and the bus task. */
esp_err_t uhub_init(void);

/*
 * The bus is shared with the background task that tracks attach/detach.
 * Hold the lock around a sequence of calls that must see a stable device tree.
 * The lock is recursive; every function below takes it too.
 */
void uhub_lock(void);
void uhub_unlock(void);

/* Process pending port changes now (also done in the background every scan interval). */
void uhub_rescan(void);

/* Snapshot of all attached devices (hubs and others), parents before children. Returns the count. */
int uhub_list(uhub_dev_t *out, int max);

/* GET_STATUS(port) of a hub: wPortStatus / wPortChange. `change` may be NULL. Ports count from 1. */
esp_err_t uhub_get_port_status(uint8_t hub_addr, int port, uint16_t *status, uint16_t *change);

/* SET_FEATURE / CLEAR_FEATURE(PORT_POWER) on one hub port. */
esp_err_t uhub_set_port_power(uint8_t hub_addr, int port, bool on);

/* Reset a device (port reset from its parent, or root port reset) and enumerate it again. */
esp_err_t uhub_reset(uint8_t addr);

/* Save the hub's powered-port mask to NVS (key: hub location), if persistence is enabled. */
esp_err_t uhub_save_power_state(uint8_t hub_addr);

#ifdef __cplusplus
}
#endif
