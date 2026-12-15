#ifdef USE_ESP32

#include "usb_bus.h"

#include <cctype>
#include <cstdio>
#include <cstring>

#include "esp_intr_alloc.h"
#include "esp_private/usb_phy.h"
#include "usb/usb_types_ch9.h"

#include "esphome/core/log.h"

#include "esp_idf_version.h"
#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 5, 6) || ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 6, 0)
#error "uhubctl uses private ESP-IDF USB headers bundled from ESP-IDF 5.5.6; build with ESP-IDF 5.5.6 or a later 5.5.x"
#endif

// Private ESP-IDF USB headers, copied unchanged from ESP-IDF v5.5.6 components/usb/private_include
// (Apache-2.0). They are not on the include path of external code; keep them in sync with the IDF version.
#include "hcd.h"
#include "usb_private.h"

namespace esphome::uhubctl {

static const char *const TAG = "uhubctl.bus";

// bRequest
static constexpr uint8_t REQ_GET_STATUS = 0x00;
static constexpr uint8_t REQ_CLEAR_FEATURE = 0x01;
static constexpr uint8_t REQ_SET_FEATURE = 0x03;
static constexpr uint8_t REQ_SET_ADDRESS = 0x05;
static constexpr uint8_t REQ_GET_DESCRIPTOR = 0x06;
static constexpr uint8_t REQ_SET_CONFIGURATION = 0x09;

// bmRequestType
static constexpr uint8_t RT_STD_DEV_IN = 0x80;
static constexpr uint8_t RT_STD_DEV_OUT = 0x00;
static constexpr uint8_t RT_CLASS_DEV_IN = 0xA0;
static constexpr uint8_t RT_CLASS_OTHER_IN = 0xA3;
static constexpr uint8_t RT_CLASS_OTHER_OUT = 0x23;

// Hub port feature selectors (USB 2.0 Table 11-17)
static constexpr uint16_t FEAT_PORT_ENABLE = 1;
static constexpr uint16_t FEAT_PORT_RESET = 4;
static constexpr uint16_t FEAT_PORT_POWER = 8;
static constexpr uint16_t FEAT_C_PORT_CONNECTION = 16;
static constexpr uint16_t FEAT_C_PORT_ENABLE = 17;
static constexpr uint16_t FEAT_C_PORT_SUSPEND = 18;
static constexpr uint16_t FEAT_C_PORT_OVER_CURRENT = 19;
static constexpr uint16_t FEAT_C_PORT_RESET = 20;

// wPortChange bits
static constexpr uint16_t C_PORT_CONNECTION = 0x0001;
static constexpr uint16_t C_PORT_ENABLE = 0x0002;
static constexpr uint16_t C_PORT_SUSPEND = 0x0004;
static constexpr uint16_t C_PORT_OVER_CURRENT = 0x0008;
static constexpr uint16_t C_PORT_RESET = 0x0010;

static constexpr uint8_t USB_DT_HUB = 0x29;
static constexpr uint16_t XFER_DATA_MAX = 255;
static constexpr uint8_t ENUM_MAX_TRIES = 5;
static constexpr uint32_t ROOT_SLOW_RETRY_MS = 10000;  // root device retry after ENUM_MAX_TRIES failures
static constexpr uint8_t HUB_MAX_FAILS = 3;            // failed scans in a row before a hub is re-enumerated

// Logical Power Switching Mode (wHubCharacteristics bits 0-1)
static constexpr int LPSM_GANGED = 0;
static constexpr int LPSM_PPPS = 1;
static constexpr int LPSM_NONE = 2;

struct UsbBus::Node {
  bool used;
  bool is_hub;
  uint8_t addr;
  uint8_t mps0;
  int8_t parent;  // index in nodes_, -1 = root port
  uint8_t parent_port;
  uint8_t path[8];  // port chain from the root port
  uint8_t path_len;
  int8_t child[MAX_PORTS + 1];
  uint8_t enum_tries[MAX_PORTS + 1];
  uint8_t fail_count;                   // scans in a row in which the hub did not answer
  uint16_t port_status[MAX_PORTS + 1];  // last GET_STATUS result per port
  int nports;
  int lpsm;
  uint16_t pwr_on_2_good_ms;
  char location[32];
  char description[DESC_LEN];
};

static inline hcd_port_handle_t as_port(void *p) { return static_cast<hcd_port_handle_t>(p); }
static inline hcd_pipe_handle_t as_pipe(void *p) { return static_cast<hcd_pipe_handle_t>(p); }
static inline urb_t *as_urb(void *p) { return static_cast<urb_t *>(p); }

// ---------------------------------------------------------------------------------------------
// HCD callbacks (ISR context)
// ---------------------------------------------------------------------------------------------

static bool port_cb(hcd_port_handle_t, hcd_port_event_t, void *user_arg, bool in_isr) {
  auto queue = static_cast<QueueHandle_t>(user_arg);
  UsbBus::Command cmd{UsbBus::Command::ROOT_EVENT, false, nullptr};
  BaseType_t hp = pdFALSE;
  if (in_isr) {
    xQueueSendFromISR(queue, &cmd, &hp);
  } else {
    xQueueSend(queue, &cmd, 0);
  }
  return hp == pdTRUE;
}

static bool pipe_cb(hcd_pipe_handle_t, hcd_pipe_event_t, void *user_arg, bool in_isr) {
  auto sem = static_cast<SemaphoreHandle_t>(user_arg);
  BaseType_t hp = pdFALSE;
  if (in_isr) {
    xSemaphoreGiveFromISR(sem, &hp);
  } else {
    xSemaphoreGive(sem);
  }
  return hp == pdTRUE;
}

// ---------------------------------------------------------------------------------------------
// Start
// ---------------------------------------------------------------------------------------------

esp_err_t UsbBus::start(const Config &config, std::vector<WatchedPort *> watched) {
  this->config_ = config;
  this->watched_ = std::move(watched);
  this->nodes_ = new Node[MAX_DEVICES]();
  this->queue_ = xQueueCreate(16, sizeof(Command));
  this->xfer_sem_ = xSemaphoreCreateBinary();
  this->snapshot_lock_ = xSemaphoreCreateMutex();
  urb_t *urb = urb_alloc(sizeof(usb_setup_packet_t) + XFER_DATA_MAX, 0);
  if (this->queue_ == nullptr || this->xfer_sem_ == nullptr || this->snapshot_lock_ == nullptr || urb == nullptr)
    return ESP_ERR_NO_MEM;
  urb->transfer.bEndpointAddress = 0;
  this->urb_ = urb;

  usb_phy_config_t phy_cfg = {};
  phy_cfg.controller = USB_PHY_CTRL_OTG;
  phy_cfg.target = USB_PHY_TARGET_INT;
  phy_cfg.otg_mode = USB_OTG_MODE_HOST;
  phy_cfg.otg_speed = USB_PHY_SPEED_UNDEFINED;
  usb_phy_handle_t phy;
  esp_err_t err = usb_new_phy(&phy_cfg, &phy);
  if (err != ESP_OK)
    return err;

  hcd_config_t hcd_cfg = {};
  hcd_cfg.intr_flags = ESP_INTR_FLAG_LEVEL1;
  hcd_cfg.peripheral_map = BIT0;  // the single USB-OTG peripheral of ESP32-S2/S3
  err = hcd_install(&hcd_cfg);
  if (err != ESP_OK)
    return err;

  hcd_port_config_t port_cfg = {};
  port_cfg.callback = port_cb;
  port_cfg.callback_arg = this->queue_;
  hcd_port_handle_t port;
  err = hcd_port_init(0, &port_cfg, &port);  // root port index (0-based since ESP-IDF 5.5.x)
  if (err != ESP_OK)
    return err;
  this->port_hdl_ = port;
  err = hcd_port_command(port, HCD_PORT_CMD_POWER_ON);
  if (err != ESP_OK)
    return err;

  if (xTaskCreate(task_trampoline, "uhubctl", 6144, this, 5, &this->task_) != pdPASS) {
    this->task_ = nullptr;
    return ESP_ERR_NO_MEM;
  }
  return ESP_OK;
}

void UsbBus::request_power(WatchedPort *port, bool on, bool transient) {
  if (!transient)
    port->desired_on.store(on);
  if (this->queue_ == nullptr)
    return;  // not started yet: applied when the hub is enumerated
  Command cmd{Command::SET_POWER, on, port};
  if (xQueueSend(this->queue_, &cmd, pdMS_TO_TICKS(50)) != pdTRUE)
    ESP_LOGW(TAG, "Command queue full, dropped power request for %s port %u", port->location.c_str(), port->port);
}

void UsbBus::read(const WatchedPort *port, bool *hub_present, uint16_t *status, char *device, size_t len) {
  xSemaphoreTake(this->snapshot_lock_, portMAX_DELAY);
  *hub_present = port->hub_present;
  *status = port->status;
  snprintf(device, len, "%s", port->device);
  xSemaphoreGive(this->snapshot_lock_);
}

void UsbBus::task_trampoline(void *arg) { static_cast<UsbBus *>(arg)->task_loop_(); }

void UsbBus::task_loop_() {
  for (;;) {
    Command cmd;
    if (xQueueReceive(this->queue_, &cmd, pdMS_TO_TICKS(this->config_.scan_interval_ms)) == pdTRUE) {
      this->handle_command_(cmd);
      // Drain whatever else is queued before scanning.
      while (xQueueReceive(this->queue_, &cmd, 0) == pdTRUE)
        this->handle_command_(cmd);
    }
    this->root_handle_events_();
    this->root_retry_();
    this->scan_();
    this->publish_snapshot_();
  }
}

void UsbBus::handle_command_(const Command &cmd) {
  if (cmd.type != Command::SET_POWER)
    return;  // ROOT_EVENT: handled by root_handle_events_() after the drain
  int idx = this->find_by_location_(cmd.port->location.c_str());
  if (idx < 0)
    return;  // hub absent; desired_on is applied when it appears
  Node &hub = this->nodes_[idx];
  if (cmd.port->port > hub.nports) {
    ESP_LOGW(TAG, "Hub %s has no port %u", hub.location, cmd.port->port);
    return;
  }
  ESP_LOGD(TAG, "Hub %s port %u: power %s", hub.location, cmd.port->port, cmd.on ? "on" : "off");
  if (this->port_feature_(hub, cmd.port->port, cmd.on, FEAT_PORT_POWER) != ESP_OK)
    ESP_LOGW(TAG, "Hub %s port %u: power request failed", hub.location, cmd.port->port);
  uint16_t st;
  if (this->port_status_(hub, cmd.port->port, &st, nullptr) == ESP_OK)
    hub.port_status[cmd.port->port] = st;
  this->publish_snapshot_();
}

// ---------------------------------------------------------------------------------------------
// Control transfers on the shared pipe
// ---------------------------------------------------------------------------------------------

void UsbBus::pipe_recover_() {
  hcd_pipe_handle_t pipe = as_pipe(this->pipe_hdl_);
  if (hcd_pipe_get_state(pipe) == HCD_PIPE_STATE_ACTIVE)
    hcd_pipe_command(pipe, HCD_PIPE_CMD_HALT);
  hcd_pipe_command(pipe, HCD_PIPE_CMD_FLUSH);
  while (hcd_urb_dequeue(pipe) != nullptr) {
  }
  hcd_pipe_command(pipe, HCD_PIPE_CMD_CLEAR);
  xSemaphoreTake(this->xfer_sem_, 0);
}

int UsbBus::ctrl_xfer_(uint8_t addr, uint8_t mps, uint8_t bm_request_type, uint8_t b_request, uint16_t w_value,
                       uint16_t w_index, void *data, uint16_t w_length) {
  if (this->pipe_hdl_ == nullptr)
    return -ESP_ERR_NOT_FOUND;
  if (w_length > XFER_DATA_MAX)
    return -ESP_ERR_INVALID_SIZE;
  hcd_pipe_handle_t pipe = as_pipe(this->pipe_hdl_);
  if (hcd_pipe_update_dev_addr(pipe, addr) != ESP_OK || hcd_pipe_update_mps(pipe, mps) != ESP_OK) {
    this->pipe_recover_();
    if (hcd_pipe_update_dev_addr(pipe, addr) != ESP_OK || hcd_pipe_update_mps(pipe, mps) != ESP_OK)
      return -ESP_ERR_INVALID_STATE;
  }

  const bool is_in = (bm_request_type & 0x80) != 0;
  urb_t *urb = as_urb(this->urb_);
  usb_transfer_t *t = &urb->transfer;
  auto *setup = reinterpret_cast<usb_setup_packet_t *>(t->data_buffer);
  setup->bmRequestType = bm_request_type;
  setup->bRequest = b_request;
  setup->wValue = w_value;
  setup->wIndex = w_index;
  setup->wLength = w_length;
  if (!is_in && w_length != 0 && data != nullptr)
    memcpy(t->data_buffer + sizeof(usb_setup_packet_t), data, w_length);
  t->num_bytes = sizeof(usb_setup_packet_t) + w_length;
  t->actual_num_bytes = 0;
  t->status = USB_TRANSFER_STATUS_COMPLETED;
  urb->hcd_ptr = nullptr;
  urb->hcd_var = 0;

  xSemaphoreTake(this->xfer_sem_, 0);
  esp_err_t err = hcd_urb_enqueue(pipe, urb);
  if (err != ESP_OK)
    return -err;
  if (xSemaphoreTake(this->xfer_sem_, pdMS_TO_TICKS(this->config_.ctrl_timeout_ms)) != pdTRUE) {
    ESP_LOGV(TAG, "addr %u req 0x%02x/0x%02x timed out", addr, bm_request_type, b_request);
    this->pipe_recover_();
    return -ESP_ERR_TIMEOUT;
  }
  if (hcd_pipe_get_event(pipe) != HCD_PIPE_EVENT_URB_DONE) {
    this->pipe_recover_();
    return -ESP_FAIL;
  }
  urb_t *done = hcd_urb_dequeue(pipe);
  if (done == nullptr || done->transfer.status != USB_TRANSFER_STATUS_COMPLETED) {
    this->pipe_recover_();
    return -ESP_FAIL;
  }
  int got = t->actual_num_bytes - static_cast<int>(sizeof(usb_setup_packet_t));
  if (got < 0)
    got = 0;
  if (is_in && data != nullptr && got > 0)
    memcpy(data, t->data_buffer + sizeof(usb_setup_packet_t), got > w_length ? w_length : got);
  return is_in ? got : 0;
}

int UsbBus::dev_ctrl_(const Node &n, uint8_t bm, uint8_t req, uint16_t val, uint16_t idx, void *data, uint16_t len) {
  return this->ctrl_xfer_(n.addr, n.mps0, bm, req, val, idx, data, len);
}

esp_err_t UsbBus::port_status_(const Node &hub, int port, uint16_t *status, uint16_t *change) {
  uint8_t buf[4] = {};
  int rc = this->dev_ctrl_(hub, RT_CLASS_OTHER_IN, REQ_GET_STATUS, 0, port, buf, sizeof(buf));
  if (rc < 0)
    return -rc;
  if (rc < 4)
    return ESP_ERR_INVALID_RESPONSE;
  if (status != nullptr)
    *status = buf[0] | (buf[1] << 8);
  if (change != nullptr)
    *change = buf[2] | (buf[3] << 8);
  return ESP_OK;
}

esp_err_t UsbBus::port_feature_(const Node &hub, int port, bool set, uint16_t feature) {
  int rc =
      this->dev_ctrl_(hub, RT_CLASS_OTHER_OUT, set ? REQ_SET_FEATURE : REQ_CLEAR_FEATURE, feature, port, nullptr, 0);
  return rc < 0 ? -rc : ESP_OK;
}

// ---------------------------------------------------------------------------------------------
// Device tree
// ---------------------------------------------------------------------------------------------

int UsbBus::find_by_location_(const char *location) const {
  for (int i = 0; i < MAX_DEVICES; i++) {
    if (this->nodes_[i].used && this->nodes_[i].is_hub && strcmp(this->nodes_[i].location, location) == 0)
      return i;
  }
  return -1;
}

uint8_t UsbBus::addr_alloc_() {
  for (int a = 1; a < 128; a++) {
    if (!this->addr_used_[a]) {
      this->addr_used_[a] = true;
      return a;
    }
  }
  return 0;
}

void UsbBus::remove_(int idx) {
  Node &n = this->nodes_[idx];
  if (!n.used)
    return;
  for (int p = 1; p <= MAX_PORTS; p++) {
    if (n.child[p] >= 0)
      this->remove_(n.child[p]);
  }
  ESP_LOGI(TAG, "Detached: %s", n.location);
  if (n.parent >= 0)
    this->nodes_[n.parent].child[n.parent_port] = -1;
  this->addr_used_[n.addr] = false;
  memset(&n, 0, sizeof(n));
}

void UsbBus::remove_all_() {
  for (int i = 0; i < MAX_DEVICES; i++) {
    if (this->nodes_[i].used && this->nodes_[i].parent < 0)
      this->remove_(i);
  }
}

static void str_desc_to_ascii(const uint8_t *sd, int len, char *out, size_t out_len) {
  out[0] = 0;
  if (len < 2 || sd[1] != USB_B_DESCRIPTOR_TYPE_STRING)
    return;
  if (sd[0] < len)
    len = sd[0];
  size_t j = 0;
  for (int i = 2; i + 1 < len && j + 1 < out_len; i += 2) {
    uint16_t c = sd[i] | (sd[i + 1] << 8);
    out[j++] = (c >= 0x20 && c < 0x7F) ? static_cast<char>(c) : '?';
  }
  out[j] = 0;
  while (j > 0 && isspace(static_cast<unsigned char>(out[j - 1])))
    out[--j] = 0;
}

void UsbBus::read_string_(const Node &n, uint8_t index, uint16_t langid, char *out, size_t out_len) {
  out[0] = 0;
  if (index == 0)
    return;
  uint8_t buf[XFER_DATA_MAX];
  int rc = this->dev_ctrl_(n, RT_STD_DEV_IN, REQ_GET_DESCRIPTOR, (USB_B_DESCRIPTOR_TYPE_STRING << 8) | index, langid,
                           buf, sizeof(buf));
  if (rc > 0)
    str_desc_to_ascii(buf, rc, out, out_len);
}

// Hubs with switchable port power start with every port off: apply the desired state.
void UsbBus::apply_initial_power_(Node &hub) {
  uint16_t mask = 0;
  for (int p = 1; p <= hub.nports; p++) {
    bool on = this->config_.default_port_power;
    for (auto *w : this->watched_) {
      if (w->port == p && w->location == hub.location)
        on = w->desired_on.load();
    }
    if (hub.lpsm == LPSM_NONE)
      on = true;  // cannot switch anyway
    this->port_feature_(hub, p, on, FEAT_PORT_POWER);
    if (on)
      mask |= 1u << (p - 1);
  }
  vTaskDelay(pdMS_TO_TICKS(hub.pwr_on_2_good_ms + 1));
  for (int p = 1; p <= hub.nports; p++)
    this->port_status_(hub, p, &hub.port_status[p], nullptr);
  ESP_LOGI(TAG, "Hub %s: port power mask 0x%04x", hub.location, mask);
}

// Enumerate the device that was just reset on (parent, port) and answers at address 0.
int UsbBus::enumerate_(int parent, uint8_t port) {
  int idx = -1;
  for (int i = 0; i < MAX_DEVICES; i++) {
    if (!this->nodes_[i].used) {
      idx = i;
      break;
    }
  }
  uint8_t addr = idx >= 0 ? this->addr_alloc_() : 0;
  if (addr == 0) {
    ESP_LOGE(TAG, "Too many devices");
    return -1;
  }

  Node &n = this->nodes_[idx];
  memset(&n, 0, sizeof(n));
  memset(n.child, -1, sizeof(n.child));
  n.parent = parent;
  n.parent_port = port;
  if (parent >= 0) {
    const Node &p = this->nodes_[parent];
    memcpy(n.path, p.path, p.path_len);
    n.path_len = p.path_len;
  }
  n.path[n.path_len++] = port;
  int len = snprintf(n.location, sizeof(n.location), "1");
  for (int k = 0; k < n.path_len && len < static_cast<int>(sizeof(n.location)); k++)
    len += snprintf(n.location + len, sizeof(n.location) - len, "%s%d", k == 0 ? "-" : ".", n.path[k]);

  uint8_t buf[XFER_DATA_MAX];
  usb_device_desc_t dd;
  char manufacturer[48], product[48], serial[48];
  int rc;

  // Device descriptor at address 0 for bMaxPacketSize0. Like Linux, ask for 64 bytes with a 64-byte MPS:
  // a device with a smaller EP0 ends the data stage with a short packet.
  rc = this->ctrl_xfer_(0, 64, RT_STD_DEV_IN, REQ_GET_DESCRIPTOR, USB_B_DESCRIPTOR_TYPE_DEVICE << 8, 0, buf, 64);
  if (rc < 8) {
    ESP_LOGV(TAG, "%s: no response at address 0 (%d)", n.location, rc);
    goto fail;
  }
  n.mps0 = buf[7];
  if (n.mps0 != 8 && n.mps0 != 16 && n.mps0 != 32 && n.mps0 != 64)
    n.mps0 = 8;
  if (this->ctrl_xfer_(0, n.mps0, RT_STD_DEV_OUT, REQ_SET_ADDRESS, addr, 0, nullptr, 0) < 0) {
    ESP_LOGV(TAG, "%s: SET_ADDRESS failed", n.location);
    goto fail;
  }
  vTaskDelay(pdMS_TO_TICKS(10));
  n.addr = addr;
  n.used = true;

  rc = this->dev_ctrl_(n, RT_STD_DEV_IN, REQ_GET_DESCRIPTOR, USB_B_DESCRIPTOR_TYPE_DEVICE << 8, 0, &dd, sizeof(dd));
  if (rc < static_cast<int>(sizeof(dd))) {
    ESP_LOGW(TAG, "%s: cannot read device descriptor", n.location);
    goto fail;
  }

  manufacturer[0] = product[0] = serial[0] = 0;
  if (dd.iManufacturer != 0 || dd.iProduct != 0 || dd.iSerialNumber != 0) {
    rc = this->dev_ctrl_(n, RT_STD_DEV_IN, REQ_GET_DESCRIPTOR, USB_B_DESCRIPTOR_TYPE_STRING << 8, 0, buf, 4);
    uint16_t langid = rc >= 4 ? (buf[2] | (buf[3] << 8)) : 0x0409;
    this->read_string_(n, dd.iManufacturer, langid, manufacturer, sizeof(manufacturer));
    this->read_string_(n, dd.iProduct, langid, product, sizeof(product));
    this->read_string_(n, dd.iSerialNumber, langid, serial, sizeof(serial));
  }

  n.is_hub = dd.bDeviceClass == USB_CLASS_HUB;
  if (n.is_hub || this->config_.configure_devices) {
    uint8_t cfg_value = 1;
    rc = this->dev_ctrl_(n, RT_STD_DEV_IN, REQ_GET_DESCRIPTOR, USB_B_DESCRIPTOR_TYPE_CONFIGURATION << 8, 0, buf, 9);
    if (rc >= 9)
      cfg_value = buf[5];
    if (this->dev_ctrl_(n, RT_STD_DEV_OUT, REQ_SET_CONFIGURATION, cfg_value, 0, nullptr, 0) < 0) {
      ESP_LOGW(TAG, "%s: SET_CONFIGURATION failed", n.location);
      if (n.is_hub)
        goto fail;
    }
  }

  if (n.is_hub) {
    rc = this->dev_ctrl_(n, RT_CLASS_DEV_IN, REQ_GET_DESCRIPTOR, USB_DT_HUB << 8, 0, buf, 16);
    if (rc < 7) {
      ESP_LOGW(TAG, "%s: cannot read hub descriptor", n.location);
      goto fail;
    }
    n.nports = buf[2] > MAX_PORTS ? MAX_PORTS : buf[2];
    n.pwr_on_2_good_ms = buf[5] * 2;
    int lpsm = buf[3] & 0x3;
    if (lpsm == LPSM_GANGED && n.nports == 1)
      lpsm = LPSM_PPPS;  // same as uhubctl: a 1-port ganged hub is per-port
    n.lpsm = lpsm >= LPSM_NONE ? LPSM_NONE : lpsm;
  }

  {
    char hub_specific[48] = "";
    if (n.is_hub) {
      snprintf(hub_specific, sizeof(hub_specific), ", USB %x.%02x, %d ports, %s", dd.bcdUSB >> 8, dd.bcdUSB & 0xFF,
               n.nports,
               n.lpsm == LPSM_PPPS     ? "ppps"
               : n.lpsm == LPSM_GANGED ? "ganged"
                                       : "nops");
    }
    snprintf(n.description, sizeof(n.description), "%04x:%04x%s%s%s%s%s%s%s", dd.idVendor, dd.idProduct,
             manufacturer[0] ? " " : "", manufacturer, product[0] ? " " : "", product, serial[0] ? " " : "", serial,
             hub_specific);
  }

  if (parent >= 0)
    this->nodes_[parent].child[port] = idx;
  ESP_LOGI(TAG, "Attached: %s [%s]", n.location, n.description);
  if (n.is_hub)
    this->apply_initial_power_(n);
  return idx;

fail:
  this->addr_used_[addr] = false;
  memset(&n, 0, sizeof(n));
  return -1;
}

int UsbBus::reset_and_enumerate_(int hub_idx, int port) {
  vTaskDelay(pdMS_TO_TICKS(100));  // connect debounce, USB 2.0 7.1.7.3
  if (this->port_feature_(this->nodes_[hub_idx], port, true, FEAT_PORT_RESET) != ESP_OK)
    return -1;
  uint16_t st = 0, ch = 0;
  bool done = false;
  for (int i = 0; i < 50; i++) {
    vTaskDelay(pdMS_TO_TICKS(10));
    if (this->port_status_(this->nodes_[hub_idx], port, &st, &ch) == ESP_OK && (ch & C_PORT_RESET) &&
        !(st & PORT_STAT_RESET)) {
      done = true;
      break;
    }
  }
  this->port_feature_(this->nodes_[hub_idx], port, false, FEAT_C_PORT_RESET);
  if (!done || !(st & PORT_STAT_ENABLE) || !(st & PORT_STAT_CONNECTION)) {
    ESP_LOGV(TAG, "%s port %d: reset failed (status 0x%04x)", this->nodes_[hub_idx].location, port, st);
    return -1;
  }
  if (st & PORT_STAT_LOW_SPEED) {
    // Would need a second pipe with PRE handling; not needed to control hubs.
    ESP_LOGD(TAG, "%s port %d: low-speed device, not enumerated", this->nodes_[hub_idx].location, port);
    this->port_feature_(this->nodes_[hub_idx], port, false, FEAT_PORT_ENABLE);
    this->nodes_[hub_idx].enum_tries[port] = ENUM_MAX_TRIES;
    return -1;
  }
  vTaskDelay(pdMS_TO_TICKS(20));  // reset recovery
  int idx = this->enumerate_(hub_idx, port);
  if (idx < 0) {
    // Disable the port so a half-enumerated device cannot answer at a reused address.
    this->port_feature_(this->nodes_[hub_idx], port, false, FEAT_PORT_ENABLE);
  }
  return idx;
}

// ---------------------------------------------------------------------------------------------
// Root port and scanning
// ---------------------------------------------------------------------------------------------

void UsbBus::root_free_pipe_() {
  if (this->pipe_hdl_ != nullptr) {
    this->pipe_recover_();
    hcd_pipe_free(as_pipe(this->pipe_hdl_));
    this->pipe_hdl_ = nullptr;
  }
}

// Reset the root port and enumerate the device on it. Returns true on success.
bool UsbBus::root_enumerate_() {
  hcd_port_handle_t port = as_port(this->port_hdl_);
  if (hcd_port_command(port, HCD_PORT_CMD_RESET) != ESP_OK) {
    ESP_LOGW(TAG, "Root port reset failed");
    return false;
  }
  usb_speed_t speed;
  if (hcd_port_get_speed(port, &speed) != ESP_OK)
    return false;
  if (this->pipe_hdl_ == nullptr) {
    hcd_pipe_config_t cfg = {};
    cfg.callback = pipe_cb;
    cfg.callback_arg = this->xfer_sem_;
    cfg.ep_desc = nullptr;  // default control pipe
    cfg.dev_speed = speed;
    cfg.dev_addr = 0;
    hcd_pipe_handle_t pipe;
    esp_err_t err = hcd_pipe_alloc(port, &cfg, &pipe);
    if (err != ESP_OK) {
      ESP_LOGE(TAG, "Pipe alloc failed: %s", esp_err_to_name(err));
      return false;
    }
    this->pipe_hdl_ = pipe;
  }
  vTaskDelay(pdMS_TO_TICKS(20));
  return this->enumerate_(-1, 1) >= 0;
}

// Enumerate the root device when it is attached but not (or no longer) enumerated: after a failed
// attempt (a hub still booting), or after a hub that stopped answering was removed. Quick retries
// first, then a slow retry for as long as it stays attached.
void UsbBus::root_retry_() {
  if (!this->root_connected_ || static_cast<int32_t>(xTaskGetTickCount() - this->root_retry_at_) < 0)
    return;
  for (int i = 0; i < MAX_DEVICES; i++) {
    if (this->nodes_[i].used && this->nodes_[i].parent < 0)
      return;  // enumerated
  }
  if (this->root_enumerate_()) {
    this->root_enum_tries_ = 0;
    return;
  }
  uint32_t delay_ms = 0;
  if (++this->root_enum_tries_ >= ENUM_MAX_TRIES) {
    delay_ms = ROOT_SLOW_RETRY_MS;
    if (this->root_enum_tries_ == ENUM_MAX_TRIES)
      ESP_LOGW(TAG, "Device on the USB port does not enumerate, retrying every %" PRIu32 " s",
               ROOT_SLOW_RETRY_MS / 1000);
  }
  this->root_retry_at_ = xTaskGetTickCount() + pdMS_TO_TICKS(delay_ms);
}

void UsbBus::root_handle_events_() {
  hcd_port_handle_t port = as_port(this->port_hdl_);
  hcd_port_event_t ev = hcd_port_handle_event(port);
  switch (ev) {
    case HCD_PORT_EVENT_CONNECTION:
      // Enumerated by root_retry_() right after this, once the connection has settled.
      this->root_connected_ = true;
      this->root_enum_tries_ = 0;
      this->root_retry_at_ = xTaskGetTickCount() + pdMS_TO_TICKS(100);  // connect debounce, USB 2.0 7.1.7.3
      break;
    case HCD_PORT_EVENT_DISCONNECTION:
    case HCD_PORT_EVENT_ERROR:
    case HCD_PORT_EVENT_OVERCURRENT:
      ESP_LOGD(TAG, "Root port event %d", ev);
      this->remove_all_();
      this->root_free_pipe_();
      this->root_connected_ = false;
      if (hcd_port_get_state(port) == HCD_PORT_STATE_RECOVERY)
        hcd_port_recover(port);
      if (hcd_port_get_state(port) == HCD_PORT_STATE_NOT_POWERED)
        hcd_port_command(port, HCD_PORT_CMD_POWER_ON);
      break;
    default:
      break;
  }
}

void UsbBus::scan_hub_(int idx) {
  for (int port = 1; port <= this->nodes_[idx].nports; port++) {
    Node &hub = this->nodes_[idx];
    if (!hub.used || !hub.is_hub)
      return;
    uint16_t st, ch;
    if (this->port_status_(hub, port, &st, &ch) != ESP_OK) {
      // Unplugged: the parent's scan removes it. Still attached but not answering (hung firmware):
      // remove it after a few scans, so its ports stop showing stale state; it is then reset and
      // enumerated again by its parent's scan, or by root_retry_() for the hub on the root port.
      if (++hub.fail_count >= HUB_MAX_FAILS) {
        ESP_LOGW(TAG, "Hub %s does not answer, enumerating it again", hub.location);
        if (hub.parent >= 0)
          this->nodes_[hub.parent].enum_tries[hub.parent_port] = 0;
        this->remove_(idx);
      }
      return;
    }
    hub.fail_count = 0;
    hub.port_status[port] = st;
    if (ch & C_PORT_CONNECTION) {
      this->port_feature_(hub, port, false, FEAT_C_PORT_CONNECTION);
      hub.enum_tries[port] = 0;
      if (hub.child[port] >= 0)
        this->remove_(hub.child[port]);
    }
    if (ch & C_PORT_ENABLE)
      this->port_feature_(hub, port, false, FEAT_C_PORT_ENABLE);
    if (ch & C_PORT_SUSPEND)
      this->port_feature_(hub, port, false, FEAT_C_PORT_SUSPEND);
    if (ch & C_PORT_OVER_CURRENT) {
      ESP_LOGW(TAG, "Hub %s port %d: over-current %s", hub.location, port,
               (st & PORT_STAT_OVERCURRENT) ? "detected" : "cleared");
      this->port_feature_(hub, port, false, FEAT_C_PORT_OVER_CURRENT);
    }
    if (ch & C_PORT_RESET)
      this->port_feature_(hub, port, false, FEAT_C_PORT_RESET);

    bool connected = (st & PORT_STAT_CONNECTION) && (st & PORT_STAT_POWER);
    if (!connected && hub.child[port] >= 0)
      this->remove_(hub.child[port]);
    if (connected && hub.child[port] < 0 && hub.enum_tries[port] < ENUM_MAX_TRIES) {
      // A device that is still booting may not answer yet: retry on the next scans.
      if (this->reset_and_enumerate_(idx, port) < 0) {
        Node &h = this->nodes_[idx];
        if (++h.enum_tries[port] == ENUM_MAX_TRIES)
          ESP_LOGW(TAG, "Hub %s port %d: device does not enumerate, giving up until it reconnects", h.location, port);
      }
      if (this->port_status_(this->nodes_[idx], port, &st, nullptr) == ESP_OK)
        this->nodes_[idx].port_status[port] = st;
    }
  }
}

void UsbBus::scan_() {
  if (this->pipe_hdl_ == nullptr)
    return;
  // Parents have shorter paths; going by depth reaches new children in the same pass.
  for (int depth = 1; depth <= 7; depth++) {
    for (int i = 0; i < MAX_DEVICES; i++) {
      if (this->nodes_[i].used && this->nodes_[i].is_hub && this->nodes_[i].path_len == depth)
        this->scan_hub_(i);
    }
  }
}

void UsbBus::publish_snapshot_() {
  bool changed = false;
  xSemaphoreTake(this->snapshot_lock_, portMAX_DELAY);
  for (auto *w : this->watched_) {
    int idx = this->find_by_location_(w->location.c_str());
    bool present = idx >= 0 && w->port <= this->nodes_[idx].nports;
    uint16_t status = present ? this->nodes_[idx].port_status[w->port] : 0;
    const char *device = "";
    if (present && this->nodes_[idx].child[w->port] >= 0)
      device = this->nodes_[this->nodes_[idx].child[w->port]].description;
    if (present != w->hub_present || status != w->status || strcmp(device, w->device) != 0) {
      w->hub_present = present;
      w->status = status;
      snprintf(w->device, sizeof(w->device), "%s", device);
      changed = true;
    }
  }
  xSemaphoreGive(this->snapshot_lock_);
  if (changed)
    this->generation_.fetch_add(1);
}

}  // namespace esphome::uhubctl

#endif  // USE_ESP32
