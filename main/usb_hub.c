/*
 * Minimal USB host for hub control on ESP32-S3 - see usb_hub.h.
 *
 * Layers used (ESP-IDF v5.5 "usb" component):
 *   usb_new_phy()  - internal PHY in host mode
 *   hcd_*          - host controller driver (private API: components/usb/private_include/hcd.h)
 *
 * One root port, one default control pipe. Before every transfer the pipe is
 * pointed at the target address and MPS with hcd_pipe_update_dev_addr/mps.
 * All bus access is serialised by s_lock (recursive mutex).
 */
#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_intr_alloc.h"
#include "esp_private/usb_phy.h"
#include "nvs.h"
#include "hcd.h"
#include "usb_private.h"
#include "usb/usb_types_ch9.h"
#include "usb_hub.h"

static const char *TAG = "uhub";

#ifdef CONFIG_UHUBCTL_POWER_ON_ATTACH
#define POWER_ON_ATTACH 1
#else
#define POWER_ON_ATTACH 0
#endif
#ifdef CONFIG_UHUBCTL_CONFIGURE_DEVICES
#define CONFIGURE_DEVICES 1
#else
#define CONFIGURE_DEVICES 0
#endif

/* bRequest */
#define REQ_GET_STATUS          0x00
#define REQ_CLEAR_FEATURE       0x01
#define REQ_SET_FEATURE         0x03
#define REQ_SET_ADDRESS         0x05
#define REQ_GET_DESCRIPTOR      0x06
#define REQ_SET_CONFIGURATION   0x09

/* bmRequestType */
#define RT_STD_DEV_IN           0x80
#define RT_STD_DEV_OUT          0x00
#define RT_CLASS_DEV_IN         0xA0
#define RT_CLASS_OTHER_IN       0xA3
#define RT_CLASS_OTHER_OUT      0x23

/* Hub port feature selectors (USB 2.0 Table 11-17) */
#define FEAT_PORT_ENABLE        1
#define FEAT_PORT_RESET         4
#define FEAT_PORT_POWER         8
#define FEAT_C_PORT_CONNECTION  16
#define FEAT_C_PORT_ENABLE      17
#define FEAT_C_PORT_SUSPEND     18
#define FEAT_C_PORT_OVER_CURRENT 19
#define FEAT_C_PORT_RESET       20

/* wPortChange bits */
#define C_PORT_CONNECTION       0x0001
#define C_PORT_ENABLE           0x0002
#define C_PORT_SUSPEND          0x0004
#define C_PORT_OVER_CURRENT     0x0008
#define C_PORT_RESET            0x0010

#define USB_DT_HUB              0x29
#define XFER_DATA_MAX           255
#define CTRL_TIMEOUT_MS         CONFIG_UHUBCTL_CTRL_TIMEOUT_MS
#define NVS_NAMESPACE           "uhubctl"
#define ENUM_MAX_TRIES          5

typedef struct {
    bool        used;
    uint8_t     mps0;
    int8_t      parent;                     /* index in s_devs, -1 = root port */
    uint8_t     path[8];                    /* port chain from the root port */
    uint8_t     path_len;
    int8_t      child[UHUB_MAX_PORTS + 1];  /* index in s_devs per port, -1 = none */
    uint8_t     enum_tries[UHUB_MAX_PORTS + 1]; /* failed enumeration attempts since last connect */
    uhub_dev_t  info;
} node_t;

static SemaphoreHandle_t s_lock;
static SemaphoreHandle_t s_port_sem;   /* root port event (from ISR) */
static SemaphoreHandle_t s_xfer_sem;   /* pipe event (from ISR) */
static hcd_port_handle_t s_port;
static hcd_pipe_handle_t s_pipe;
static urb_t *s_urb;
static usb_speed_t s_root_speed;
static bool s_root_enum_failed;

static node_t s_devs[UHUB_MAX_DEVS];
static bool s_addr_used[128];

/* ------------------------------------------------------------------------- */
/* Callbacks (ISR)                                                           */
/* ------------------------------------------------------------------------- */

static bool port_cb(hcd_port_handle_t port_hdl, hcd_port_event_t event, void *arg, bool in_isr)
{
    BaseType_t hp = pdFALSE;
    xSemaphoreGiveFromISR(s_port_sem, &hp);
    return hp == pdTRUE;
}

static bool pipe_cb(hcd_pipe_handle_t pipe_hdl, hcd_pipe_event_t event, void *arg, bool in_isr)
{
    BaseType_t hp = pdFALSE;
    if (in_isr) {
        xSemaphoreGiveFromISR(s_xfer_sem, &hp);
    } else {
        xSemaphoreGive(s_xfer_sem);
    }
    return hp == pdTRUE;
}

/* ------------------------------------------------------------------------- */
/* Control transfers on the shared pipe                                      */
/* ------------------------------------------------------------------------- */

static void pipe_recover(void)
{
    if (hcd_pipe_get_state(s_pipe) == HCD_PIPE_STATE_ACTIVE) {
        hcd_pipe_command(s_pipe, HCD_PIPE_CMD_HALT);
    }
    hcd_pipe_command(s_pipe, HCD_PIPE_CMD_FLUSH);
    while (hcd_urb_dequeue(s_pipe) != NULL) {
    }
    hcd_pipe_command(s_pipe, HCD_PIPE_CMD_CLEAR);
    xSemaphoreTake(s_xfer_sem, 0);
}

/* Returns bytes received for IN, 0 for OUT, or -ESP_ERR_x. */
static int ctrl_xfer(uint8_t addr, uint8_t mps, uint8_t bm_request_type, uint8_t b_request,
                     uint16_t w_value, uint16_t w_index, void *data, uint16_t w_length)
{
    if (s_pipe == NULL) {
        return -ESP_ERR_NOT_FOUND;
    }
    if (w_length > XFER_DATA_MAX) {
        return -ESP_ERR_INVALID_SIZE;
    }
    if (hcd_pipe_update_dev_addr(s_pipe, addr) != ESP_OK || hcd_pipe_update_mps(s_pipe, mps) != ESP_OK) {
        pipe_recover();
        if (hcd_pipe_update_dev_addr(s_pipe, addr) != ESP_OK || hcd_pipe_update_mps(s_pipe, mps) != ESP_OK) {
            return -ESP_ERR_INVALID_STATE;
        }
    }

    const bool is_in = (bm_request_type & 0x80) != 0;
    usb_transfer_t *t = &s_urb->transfer;
    usb_setup_packet_t *setup = (usb_setup_packet_t *)t->data_buffer;
    setup->bmRequestType = bm_request_type;
    setup->bRequest = b_request;
    setup->wValue = w_value;
    setup->wIndex = w_index;
    setup->wLength = w_length;
    if (!is_in && w_length && data) {
        memcpy(t->data_buffer + sizeof(usb_setup_packet_t), data, w_length);
    }
    t->num_bytes = sizeof(usb_setup_packet_t) + w_length;
    t->actual_num_bytes = 0;
    t->status = USB_TRANSFER_STATUS_COMPLETED;
    s_urb->hcd_ptr = NULL;
    s_urb->hcd_var = 0;

    xSemaphoreTake(s_xfer_sem, 0);
    esp_err_t err = hcd_urb_enqueue(s_pipe, s_urb);
    if (err != ESP_OK) {
        return -err;
    }
    if (xSemaphoreTake(s_xfer_sem, pdMS_TO_TICKS(CTRL_TIMEOUT_MS)) != pdTRUE) {
        ESP_LOGD(TAG, "addr %d req 0x%02x/0x%02x timed out", addr, bm_request_type, b_request);
        pipe_recover();
        return -ESP_ERR_TIMEOUT;
    }
    hcd_pipe_event_t ev = hcd_pipe_get_event(s_pipe);
    if (ev != HCD_PIPE_EVENT_URB_DONE) {
        ESP_LOGD(TAG, "addr %d req 0x%02x/0x%02x pipe event %d", addr, bm_request_type, b_request, ev);
        pipe_recover();
        return -ESP_FAIL;
    }
    urb_t *done = hcd_urb_dequeue(s_pipe);
    if (done == NULL || done->transfer.status != USB_TRANSFER_STATUS_COMPLETED) {
        pipe_recover();
        return -ESP_FAIL;
    }
    int got = t->actual_num_bytes - (int)sizeof(usb_setup_packet_t);
    if (got < 0) {
        got = 0;
    }
    if (is_in && data && got) {
        memcpy(data, t->data_buffer + sizeof(usb_setup_packet_t), got > w_length ? w_length : got);
    }
    return is_in ? got : 0;
}

static inline int dev_ctrl(const node_t *d, uint8_t bm, uint8_t req, uint16_t val, uint16_t idx,
                           void *data, uint16_t len)
{
    return ctrl_xfer(d->info.addr, d->mps0, bm, req, val, idx, data, len);
}

static esp_err_t hub_port_status(const node_t *hub, int port, uint16_t *status, uint16_t *change)
{
    uint8_t buf[4] = {0};
    int rc = dev_ctrl(hub, RT_CLASS_OTHER_IN, REQ_GET_STATUS, 0, port, buf, sizeof(buf));
    if (rc < 0) {
        return -rc;
    }
    if (rc < 4) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    if (status) {
        *status = buf[0] | (buf[1] << 8);
    }
    if (change) {
        *change = buf[2] | (buf[3] << 8);
    }
    return ESP_OK;
}

static esp_err_t hub_port_feature(const node_t *hub, int port, bool set, uint16_t feature)
{
    int rc = dev_ctrl(hub, RT_CLASS_OTHER_OUT, set ? REQ_SET_FEATURE : REQ_CLEAR_FEATURE,
                      feature, port, NULL, 0);
    return rc < 0 ? -rc : ESP_OK;
}

/* ------------------------------------------------------------------------- */
/* Device table                                                              */
/* ------------------------------------------------------------------------- */

static int dev_index_by_addr(uint8_t addr)
{
    for (int i = 0; i < UHUB_MAX_DEVS; i++) {
        if (s_devs[i].used && s_devs[i].info.addr == addr) {
            return i;
        }
    }
    return -1;
}

static uint8_t addr_alloc(void)
{
    for (int a = 1; a < 128; a++) {
        if (!s_addr_used[a]) {
            s_addr_used[a] = true;
            return (uint8_t)a;
        }
    }
    return 0;
}

static void dev_remove(int idx)
{
    node_t *d = &s_devs[idx];
    if (!d->used) {
        return;
    }
    for (int p = 1; p <= UHUB_MAX_PORTS; p++) {
        if (d->child[p] >= 0) {
            dev_remove(d->child[p]);
        }
    }
    ESP_LOGI(TAG, "detached: %s [%s]", d->info.location, d->info.vendor);
    if (d->parent >= 0) {
        s_devs[d->parent].child[d->info.parent_port] = -1;
    }
    s_addr_used[d->info.addr] = false;
    memset(d, 0, sizeof(*d));
}

static void dev_remove_all(void)
{
    for (int i = 0; i < UHUB_MAX_DEVS; i++) {
        if (s_devs[i].used && s_devs[i].parent < 0) {
            dev_remove(i);
        }
    }
}

/* ------------------------------------------------------------------------- */
/* Enumeration                                                               */
/* ------------------------------------------------------------------------- */

static void str_desc_to_ascii(const uint8_t *sd, int len, char *out, size_t out_len)
{
    out[0] = 0;
    if (len < 2 || sd[1] != USB_B_DESCRIPTOR_TYPE_STRING) {
        return;
    }
    if (sd[0] < len) {
        len = sd[0];
    }
    size_t j = 0;
    for (int i = 2; i + 1 < len && j + 1 < out_len; i += 2) {
        uint16_t c = sd[i] | (sd[i + 1] << 8);
        out[j++] = (c >= 0x20 && c < 0x7F) ? (char)c : '?';
    }
    out[j] = 0;
    while (j > 0 && isspace((unsigned char)out[j - 1])) {
        out[--j] = 0;
    }
}

static void read_string(const node_t *d, uint8_t index, uint16_t langid, char *out, size_t out_len)
{
    out[0] = 0;
    if (index == 0) {
        return;
    }
    uint8_t buf[XFER_DATA_MAX];
    int rc = dev_ctrl(d, RT_STD_DEV_IN, REQ_GET_DESCRIPTOR, (USB_B_DESCRIPTOR_TYPE_STRING << 8) | index,
                      langid, buf, sizeof(buf));
    if (rc > 0) {
        str_desc_to_ascii(buf, rc, out, out_len);
    }
}

static void build_description(uhub_dev_t *info)
{
    char hub_specific[64] = "";
    if (info->is_hub) {
        const char *lpsm = info->lpsm == UHUB_LPSM_PPPS   ? "ppps"
                         : info->lpsm == UHUB_LPSM_GANGED ? "ganged" : "nops";
        snprintf(hub_specific, sizeof(hub_specific), ", USB %x.%02x, %d ports, %s",
                 info->bcd_usb >> 8, info->bcd_usb & 0xFF, info->nports, lpsm);
    }
    snprintf(info->description, sizeof(info->description), "%s%s%s%s%s%s%s%s",
             info->vendor,
             info->manufacturer[0] ? " " : "", info->manufacturer,
             info->product[0] ? " " : "", info->product,
             info->serial[0] ? " " : "", info->serial,
             hub_specific);
}

static void nvs_key_for(const node_t *d, char *key, size_t len)
{
    snprintf(key, len, "p%s", d->info.location);
}

static bool load_power_mask(const node_t *d, uint16_t *mask)
{
#if CONFIG_UHUBCTL_PERSIST_STATE
    char key[NVS_KEY_NAME_MAX_SIZE];
    nvs_key_for(d, key, sizeof(key));
    nvs_handle_t h;
    bool found = false;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        found = nvs_get_u16(h, key, mask) == ESP_OK;
        nvs_close(h);
    }
    return found;
#else
    return false;
#endif
}

/* Hubs with switchable port power start with every port off: apply the saved or default state. */
static void hub_apply_initial_power(const node_t *hub)
{
    if (hub->info.lpsm == UHUB_LPSM_NONE) {
        /* No switching: ports are powered as soon as the hub is configured. Some hubs still want the request. */
        for (int p = 1; p <= hub->info.nports; p++) {
            hub_port_feature(hub, p, true, FEAT_PORT_POWER);
        }
        return;
    }
    uint16_t mask = (uint16_t)((1u << hub->info.nports) - 1);
    bool saved = load_power_mask(hub, &mask);
    if (!saved && !POWER_ON_ATTACH) {
        return;
    }
    for (int p = 1; p <= hub->info.nports; p++) {
        hub_port_feature(hub, p, (mask >> (p - 1)) & 1, FEAT_PORT_POWER);
    }
    vTaskDelay(pdMS_TO_TICKS(hub->info.pwr_on_2_good_ms + 1));
    ESP_LOGI(TAG, "%s: applied %s port power mask 0x%04x", hub->info.location, saved ? "saved" : "default", mask);
}

/*
 * Enumerate the device that was just reset on (parent, port) and answers at address 0.
 * Returns its index in s_devs, or -1.
 */
static int enumerate(int parent, uint8_t port, usb_speed_t speed)
{
    int idx = -1;
    for (int i = 0; i < UHUB_MAX_DEVS; i++) {
        if (!s_devs[i].used) {
            idx = i;
            break;
        }
    }
    uint8_t addr = idx >= 0 ? addr_alloc() : 0;
    if (addr == 0) {
        ESP_LOGE(TAG, "too many devices");
        return -1;
    }

    node_t *d = &s_devs[idx];
    memset(d, 0, sizeof(*d));
    memset(d->child, -1, sizeof(d->child));
    d->parent = parent;
    d->info.speed = speed;
    d->info.parent_port = port;
    if (parent >= 0) {
        const node_t *p = &s_devs[parent];
        memcpy(d->path, p->path, p->path_len);
        d->path_len = p->path_len;
        d->info.parent_addr = p->info.addr;
    }
    d->path[d->path_len++] = port;
    int n = snprintf(d->info.location, sizeof(d->info.location), "1");
    for (int k = 0; k < d->path_len; k++) {
        n += snprintf(d->info.location + n, sizeof(d->info.location) - n, "%s%d", k == 0 ? "-" : ".", d->path[k]);
    }
    d->info.level = d->path_len + 1;

    uint8_t buf[XFER_DATA_MAX];
    usb_device_desc_t dd;
    int rc;

    /*
     * Device descriptor at address 0 to learn bMaxPacketSize0. Like Linux, ask for 64 bytes with a
     * 64-byte MPS: a device with a smaller EP0 ends the data stage with a short packet.
     */
    rc = ctrl_xfer(0, 64, RT_STD_DEV_IN, REQ_GET_DESCRIPTOR, USB_B_DESCRIPTOR_TYPE_DEVICE << 8, 0, buf, 64);
    if (rc < 8) {
        ESP_LOGD(TAG, "%s: no response at address 0 (%d)", d->info.location, rc);
        goto fail;
    }
    d->mps0 = buf[7];
    if (d->mps0 != 8 && d->mps0 != 16 && d->mps0 != 32 && d->mps0 != 64) {
        d->mps0 = 8;
    }
    rc = ctrl_xfer(0, d->mps0, RT_STD_DEV_OUT, REQ_SET_ADDRESS, addr, 0, NULL, 0);
    if (rc < 0) {
        ESP_LOGW(TAG, "%s: SET_ADDRESS failed", d->info.location);
        goto fail;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
    d->info.addr = addr;
    d->used = true;

    rc = dev_ctrl(d, RT_STD_DEV_IN, REQ_GET_DESCRIPTOR, USB_B_DESCRIPTOR_TYPE_DEVICE << 8, 0, &dd, sizeof(dd));
    if (rc < (int)sizeof(dd)) {
        ESP_LOGW(TAG, "%s: cannot read device descriptor", d->info.location);
        goto fail;
    }
    d->info.vid = dd.idVendor;
    d->info.pid = dd.idProduct;
    d->info.bcd_usb = dd.bcdUSB;
    snprintf(d->info.vendor, sizeof(d->info.vendor), "%04x:%04x", dd.idVendor, dd.idProduct);

    if (dd.iManufacturer || dd.iProduct || dd.iSerialNumber) {
        rc = dev_ctrl(d, RT_STD_DEV_IN, REQ_GET_DESCRIPTOR, USB_B_DESCRIPTOR_TYPE_STRING << 8, 0, buf, 4);
        uint16_t langid = rc >= 4 ? (buf[2] | (buf[3] << 8)) : 0x0409;
        read_string(d, dd.iManufacturer, langid, d->info.manufacturer, sizeof(d->info.manufacturer));
        read_string(d, dd.iProduct, langid, d->info.product, sizeof(d->info.product));
        read_string(d, dd.iSerialNumber, langid, d->info.serial, sizeof(d->info.serial));
    }

    d->info.is_hub = dd.bDeviceClass == USB_CLASS_HUB;
    if (d->info.is_hub || CONFIGURE_DEVICES) {
        uint8_t cfg_value = 1;
        rc = dev_ctrl(d, RT_STD_DEV_IN, REQ_GET_DESCRIPTOR, USB_B_DESCRIPTOR_TYPE_CONFIGURATION << 8, 0, buf, 9);
        if (rc >= 9) {
            cfg_value = buf[5];
        }
        rc = dev_ctrl(d, RT_STD_DEV_OUT, REQ_SET_CONFIGURATION, cfg_value, 0, NULL, 0);
        if (rc < 0) {
            ESP_LOGW(TAG, "%s: SET_CONFIGURATION failed", d->info.location);
            if (d->info.is_hub) {
                goto fail;
            }
        }
    }

    if (d->info.is_hub) {
        rc = dev_ctrl(d, RT_CLASS_DEV_IN, REQ_GET_DESCRIPTOR, USB_DT_HUB << 8, 0, buf, 16);
        if (rc < 7) {
            ESP_LOGW(TAG, "%s: cannot read hub descriptor", d->info.location);
            goto fail;
        }
        d->info.nports = buf[2] > UHUB_MAX_PORTS ? UHUB_MAX_PORTS : buf[2];
        uint16_t characteristics = buf[3] | (buf[4] << 8);
        d->info.pwr_on_2_good_ms = buf[5] * 2;
        int lpsm = characteristics & 0x3;
        if (lpsm == UHUB_LPSM_GANGED && d->info.nports == 1) {
            lpsm = UHUB_LPSM_PPPS;  /* same as uhubctl: 1-port ganged == per-port */
        }
        d->info.lpsm = lpsm >= UHUB_LPSM_NONE ? UHUB_LPSM_NONE : lpsm;
    }

    build_description(&d->info);
    if (parent >= 0) {
        s_devs[parent].child[port] = idx;
    }
    ESP_LOGI(TAG, "attached: %s [%s]", d->info.location, d->info.description);

    if (d->info.is_hub) {
        hub_apply_initial_power(d);
    }
    return idx;

fail:
    s_addr_used[addr] = false;
    memset(d, 0, sizeof(*d));
    return -1;
}

/* Reset a hub port, then enumerate what is on it. */
static int reset_and_enumerate(int hub_idx, int port)
{
    node_t *hub = &s_devs[hub_idx];
    vTaskDelay(pdMS_TO_TICKS(100));     /* connect debounce, USB 2.0 7.1.7.3 */
    if (hub_port_feature(hub, port, true, FEAT_PORT_RESET) != ESP_OK) {
        return -1;
    }
    uint16_t st = 0, ch = 0;
    bool done = false;
    for (int i = 0; i < 50; i++) {
        vTaskDelay(pdMS_TO_TICKS(10));
        if (hub_port_status(hub, port, &st, &ch) == ESP_OK && (ch & C_PORT_RESET) && !(st & USB_PORT_STAT_RESET)) {
            done = true;
            break;
        }
    }
    hub_port_feature(hub, port, false, FEAT_C_PORT_RESET);
    if (!done || !(st & USB_PORT_STAT_ENABLE) || !(st & USB_PORT_STAT_CONNECTION)) {
        ESP_LOGW(TAG, "%s.%d: port reset failed (status 0x%04x)", hub->info.location, port, st);
        return -1;
    }
    if (st & USB_PORT_STAT_LOW_SPEED) {
        /* Would need a second pipe with PRE handling; not needed to control hubs. */
        ESP_LOGI(TAG, "%s.%d: low-speed device, not enumerated", hub->info.location, port);
        hub_port_feature(hub, port, false, FEAT_PORT_ENABLE);
        return -1;
    }
    vTaskDelay(pdMS_TO_TICKS(20));      /* reset recovery */
    int idx = enumerate(hub_idx, port, USB_SPEED_FULL);
    if (idx < 0) {
        /* Disable the port so a half-enumerated device cannot answer at a reused address. */
        hub_port_feature(&s_devs[hub_idx], port, false, FEAT_PORT_ENABLE);
    }
    return idx;
}

/* ------------------------------------------------------------------------- */
/* Root port and scanning                                                    */
/* ------------------------------------------------------------------------- */

static void root_free_pipe(void)
{
    if (s_pipe) {
        pipe_recover();
        hcd_pipe_free(s_pipe);
        s_pipe = NULL;
    }
}

static void root_enumerate(void)
{
    if (hcd_port_command(s_port, HCD_PORT_CMD_RESET) != ESP_OK) {
        ESP_LOGE(TAG, "root port reset failed");
        return;
    }
    if (hcd_port_get_speed(s_port, &s_root_speed) != ESP_OK) {
        return;
    }
    if (s_pipe == NULL) {
        hcd_pipe_config_t cfg = {
            .callback = pipe_cb,
            .callback_arg = NULL,
            .context = NULL,
            .ep_desc = NULL,    /* default control pipe */
            .dev_speed = s_root_speed,
            .dev_addr = 0,
        };
        esp_err_t err = hcd_pipe_alloc(s_port, &cfg, &s_pipe);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "pipe alloc: %s", esp_err_to_name(err));
            s_pipe = NULL;
            return;
        }
    }
    vTaskDelay(pdMS_TO_TICKS(20));
    s_root_enum_failed = enumerate(-1, 1, s_root_speed) < 0;
}

static void root_handle_events(void)
{
    hcd_port_event_t ev = hcd_port_handle_event(s_port);
    switch (ev) {
    case HCD_PORT_EVENT_CONNECTION:
        ESP_LOGD(TAG, "root port: connection");
        root_enumerate();
        break;
    case HCD_PORT_EVENT_DISCONNECTION:
    case HCD_PORT_EVENT_ERROR:
    case HCD_PORT_EVENT_OVERCURRENT:
        ESP_LOGD(TAG, "root port: event %d", ev);
        dev_remove_all();
        root_free_pipe();
        s_root_enum_failed = false;
        if (hcd_port_get_state(s_port) == HCD_PORT_STATE_RECOVERY) {
            ESP_ERROR_CHECK(hcd_port_recover(s_port));
        }
        if (hcd_port_get_state(s_port) == HCD_PORT_STATE_NOT_POWERED) {
            ESP_ERROR_CHECK(hcd_port_command(s_port, HCD_PORT_CMD_POWER_ON));
        }
        break;
    default:
        break;
    }
}

static void scan_hub(int idx)
{
    for (int port = 1; port <= s_devs[idx].info.nports; port++) {
        node_t *hub = &s_devs[idx];
        if (!hub->used || !hub->info.is_hub) {
            return;
        }
        uint16_t st, ch;
        if (hub_port_status(hub, port, &st, &ch) != ESP_OK) {
            return;     /* hub went away; its parent's scan removes it */
        }
        if (ch & C_PORT_CONNECTION) {
            hub_port_feature(hub, port, false, FEAT_C_PORT_CONNECTION);
            hub->enum_tries[port] = 0;
            if (hub->child[port] >= 0) {
                dev_remove(hub->child[port]);
            }
        }
        if (ch & C_PORT_ENABLE) {
            hub_port_feature(hub, port, false, FEAT_C_PORT_ENABLE);
        }
        if (ch & C_PORT_SUSPEND) {
            hub_port_feature(hub, port, false, FEAT_C_PORT_SUSPEND);
        }
        if (ch & C_PORT_OVER_CURRENT) {
            ESP_LOGW(TAG, "%s port %d: over-current %s", hub->info.location, port,
                     (st & USB_PORT_STAT_OVERCURRENT) ? "detected" : "cleared");
            hub_port_feature(hub, port, false, FEAT_C_PORT_OVER_CURRENT);
        }
        if (ch & C_PORT_RESET) {
            hub_port_feature(hub, port, false, FEAT_C_PORT_RESET);
        }

        bool connected = (st & USB_PORT_STAT_CONNECTION) && (st & USB_PORT_STAT_POWER);
        if (!connected && hub->child[port] >= 0) {
            dev_remove(hub->child[port]);
        }
        if (connected && hub->child[port] < 0 && hub->enum_tries[port] < ENUM_MAX_TRIES) {
            /* A device that is still booting may not answer yet: retry on the next scans. */
            if (reset_and_enumerate(idx, port) < 0) {
                s_devs[idx].enum_tries[port]++;
                if (s_devs[idx].enum_tries[port] == ENUM_MAX_TRIES) {
                    ESP_LOGW(TAG, "%s port %d: giving up on the device until it reconnects",
                             s_devs[idx].info.location, port);
                }
            }
        }
    }
}

static void scan(void)
{
    if (s_pipe == NULL) {
        return;
    }
    /* Parents have a shorter path; scanning by depth reaches new children in the same pass. */
    for (int depth = 1; depth <= 7; depth++) {
        for (int i = 0; i < UHUB_MAX_DEVS; i++) {
            if (s_devs[i].used && s_devs[i].info.is_hub && s_devs[i].path_len == depth) {
                scan_hub(i);
            }
        }
    }
}

static void bus_task(void *arg)
{
    for (;;) {
        xSemaphoreTake(s_port_sem, pdMS_TO_TICKS(CONFIG_UHUBCTL_SCAN_INTERVAL_MS));
        uhub_lock();
        root_handle_events();
        scan();
        uhub_unlock();
    }
}

/* ------------------------------------------------------------------------- */
/* Public API                                                                */
/* ------------------------------------------------------------------------- */

esp_err_t uhub_init(void)
{
    s_lock = xSemaphoreCreateRecursiveMutex();
    s_port_sem = xSemaphoreCreateBinary();
    s_xfer_sem = xSemaphoreCreateBinary();
    s_urb = urb_alloc(sizeof(usb_setup_packet_t) + XFER_DATA_MAX, 0);
    if (!s_lock || !s_port_sem || !s_xfer_sem || !s_urb) {
        return ESP_ERR_NO_MEM;
    }
    s_urb->transfer.bEndpointAddress = 0;

    usb_phy_config_t phy_cfg = {
        .controller = USB_PHY_CTRL_OTG,
        .target = USB_PHY_TARGET_INT,
        .otg_mode = USB_OTG_MODE_HOST,
        .otg_speed = USB_PHY_SPEED_UNDEFINED,
        .ext_io_conf = NULL,
        .otg_io_conf = NULL,
    };
    usb_phy_handle_t phy;
    esp_err_t err = usb_new_phy(&phy_cfg, &phy);
    if (err != ESP_OK) {
        return err;
    }
    hcd_config_t hcd_cfg = {
        .intr_flags = ESP_INTR_FLAG_LEVEL1,
        .fifo_config = NULL,
    };
    err = hcd_install(&hcd_cfg);
    if (err != ESP_OK) {
        return err;
    }
    hcd_port_config_t port_cfg = {
        .callback = port_cb,
        .callback_arg = NULL,
        .context = NULL,
    };
    err = hcd_port_init(1, &port_cfg, &s_port);
    if (err != ESP_OK) {
        return err;
    }
    err = hcd_port_command(s_port, HCD_PORT_CMD_POWER_ON);
    if (err != ESP_OK) {
        return err;
    }
    xTaskCreatePinnedToCore(bus_task, "usb_bus", 6144, NULL, 5, NULL, 0);
    return ESP_OK;
}

void uhub_lock(void)
{
    xSemaphoreTakeRecursive(s_lock, portMAX_DELAY);
}

void uhub_unlock(void)
{
    xSemaphoreGiveRecursive(s_lock);
}

void uhub_rescan(void)
{
    uhub_lock();
    root_handle_events();
    scan();
    uhub_unlock();
}

int uhub_list(uhub_dev_t *out, int max)
{
    int n = 0;
    uhub_lock();
    for (int depth = 1; depth <= 8; depth++) {
        for (int i = 0; i < UHUB_MAX_DEVS && n < max; i++) {
            if (s_devs[i].used && s_devs[i].path_len == depth) {
                out[n++] = s_devs[i].info;
            }
        }
    }
    uhub_unlock();
    return n;
}

static esp_err_t hub_by_addr(uint8_t addr, int port, node_t **hub)
{
    int idx = dev_index_by_addr(addr);
    if (idx < 0 || !s_devs[idx].info.is_hub) {
        return ESP_ERR_NOT_FOUND;
    }
    if (port < 1 || port > s_devs[idx].info.nports) {
        return ESP_ERR_INVALID_ARG;
    }
    *hub = &s_devs[idx];
    return ESP_OK;
}

esp_err_t uhub_get_port_status(uint8_t hub_addr, int port, uint16_t *status, uint16_t *change)
{
    uhub_lock();
    node_t *hub;
    esp_err_t err = hub_by_addr(hub_addr, port, &hub);
    if (err == ESP_OK) {
        err = hub_port_status(hub, port, status, change);
    }
    uhub_unlock();
    return err;
}

esp_err_t uhub_set_port_power(uint8_t hub_addr, int port, bool on)
{
    uhub_lock();
    node_t *hub;
    esp_err_t err = hub_by_addr(hub_addr, port, &hub);
    if (err == ESP_OK) {
        err = hub_port_feature(hub, port, on, FEAT_PORT_POWER);
    }
    uhub_unlock();
    return err;
}

esp_err_t uhub_reset(uint8_t addr)
{
    uhub_lock();
    esp_err_t err;
    int idx = dev_index_by_addr(addr);
    if (idx < 0) {
        err = ESP_ERR_NOT_FOUND;
    } else if (s_devs[idx].parent < 0) {
        dev_remove_all();
        root_enumerate();
        err = s_root_enum_failed ? ESP_FAIL : ESP_OK;
    } else {
        int parent = s_devs[idx].parent;
        int port = s_devs[idx].info.parent_port;
        dev_remove(idx);
        err = reset_and_enumerate(parent, port) >= 0 ? ESP_OK : ESP_FAIL;
    }
    if (err == ESP_OK) {
        scan();
    }
    uhub_unlock();
    return err;
}

esp_err_t uhub_save_power_state(uint8_t hub_addr)
{
#if CONFIG_UHUBCTL_PERSIST_STATE
    uhub_lock();
    int idx = dev_index_by_addr(hub_addr);
    if (idx < 0 || !s_devs[idx].info.is_hub) {
        uhub_unlock();
        return ESP_ERR_NOT_FOUND;
    }
    const node_t *hub = &s_devs[idx];
    uint16_t mask = 0;
    esp_err_t err = ESP_OK;
    for (int port = 1; port <= hub->info.nports && err == ESP_OK; port++) {
        uint16_t st;
        err = hub_port_status(hub, port, &st, NULL);
        if (err == ESP_OK && (st & USB_PORT_STAT_POWER)) {
            mask |= 1u << (port - 1);
        }
    }
    char key[NVS_KEY_NAME_MAX_SIZE];
    nvs_key_for(hub, key, sizeof(key));
    uhub_unlock();
    if (err != ESP_OK) {
        return err;
    }

    nvs_handle_t h;
    err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    uint16_t old;
    if (nvs_get_u16(h, key, &old) != ESP_OK || old != mask) {
        err = nvs_set_u16(h, key, mask);
        if (err == ESP_OK) {
            err = nvs_commit(h);
        }
    }
    nvs_close(h);
    return err;
#else
    return ESP_OK;
#endif
}
