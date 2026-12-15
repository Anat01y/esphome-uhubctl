#pragma once

#ifdef USE_ESP32

#include <atomic>
#include <cstdint>
#include <string>
#include <vector>

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include "esp_err.h"

namespace esphome::uhubctl {

static constexpr int MAX_PORTS = 14;  // uhubctl's limit
static constexpr int MAX_DEVICES = 32;
static constexpr size_t DESC_LEN = 256;

// wPortStatus bits (USB 2.0 Table 11-21)
static constexpr uint16_t PORT_STAT_CONNECTION = 0x0001;
static constexpr uint16_t PORT_STAT_ENABLE = 0x0002;
static constexpr uint16_t PORT_STAT_SUSPEND = 0x0004;
static constexpr uint16_t PORT_STAT_OVERCURRENT = 0x0008;
static constexpr uint16_t PORT_STAT_RESET = 0x0010;
static constexpr uint16_t PORT_STAT_POWER = 0x0100;
static constexpr uint16_t PORT_STAT_LOW_SPEED = 0x0200;
static constexpr uint16_t PORT_STAT_HIGH_SPEED = 0x0400;

/// A hub port that YAML entities refer to, by uhubctl location ("1-1.3") and port number.
/// Owned by UhubctlComponent; the bus task fills the state fields under the snapshot lock.
struct WatchedPort {
  std::string location;
  uint8_t port{0};
  std::atomic<bool> desired_on{true};  // power state to apply when the hub (re)appears
  // Written by the bus task, read by the main loop, guarded by UsbBus::snapshot_lock_.
  bool hub_present{false};
  uint16_t status{0};
  char device[DESC_LEN]{};  // description of the device on the port, "" if none or not enumerated
};

/**
 * Minimal USB host for hub control on ESP32-S2/S3 (USB OTG, Full Speed), built directly on the
 * ESP-IDF HCD layer instead of the USB Host Library.
 *
 * The OTG controller has 8 host channels and the IDF stack spends one per pipe (a hub needs 2),
 * so a 16-port hub made of 5 hub chips does not fit. Here one default control pipe is shared by
 * every device and re-targeted to each address before a request. Hub interrupt endpoints are
 * not used: hub ports are polled with GET_STATUS.
 *
 * All USB work happens in one FreeRTOS task. Other tasks only queue commands and read the
 * WatchedPort snapshot.
 */
class UsbBus {
 public:
  struct Config {
    uint32_t scan_interval_ms{500};
    uint32_t ctrl_timeout_ms{500};
    bool configure_devices{true};
    bool default_port_power{true};  // initial power of ports that have no WatchedPort
  };

  esp_err_t start(const Config &config, std::vector<WatchedPort *> watched);

  /// Queue a power change. Safe from any task. A transient change (power cycle) does not
  /// update the state applied when the hub (re)appears.
  void request_power(WatchedPort *port, bool on, bool transient = false);

  /// Incremented whenever the snapshot (any WatchedPort state) changes.
  uint32_t generation() const { return this->generation_.load(); }
  /// Copy a WatchedPort's state under the snapshot lock.
  void read(const WatchedPort *port, bool *hub_present, uint16_t *status, char *device, size_t len);

  bool is_running() const { return this->task_ != nullptr; }

  /// Command queue item; the root port ISR also queues one (ROOT_EVENT) to wake the task.
  struct Command {
    enum Type : uint8_t { ROOT_EVENT, SET_POWER } type;
    bool on;
    WatchedPort *port;
  };

 protected:
  struct Node;

  static void task_trampoline(void *arg);
  void task_loop_();

  // Control transfers on the shared pipe. Return bytes received (IN), 0 (OUT) or -esp_err_t.
  int ctrl_xfer_(uint8_t addr, uint8_t mps, uint8_t bm_request_type, uint8_t b_request, uint16_t w_value,
                 uint16_t w_index, void *data, uint16_t w_length);
  int dev_ctrl_(const Node &n, uint8_t bm, uint8_t req, uint16_t val, uint16_t idx, void *data, uint16_t len);
  void pipe_recover_();
  esp_err_t port_status_(const Node &hub, int port, uint16_t *status, uint16_t *change);
  esp_err_t port_feature_(const Node &hub, int port, bool set, uint16_t feature);

  // Device tree.
  int find_by_location_(const char *location) const;
  uint8_t addr_alloc_();
  void remove_(int idx);
  void remove_all_();
  int enumerate_(int parent, uint8_t port);
  int reset_and_enumerate_(int hub_idx, int port);
  void read_string_(const Node &n, uint8_t index, uint16_t langid, char *out, size_t out_len);
  void apply_initial_power_(Node &hub);

  // Root port and scanning.
  bool root_enumerate_();
  void root_retry_();
  void root_handle_events_();
  void root_free_pipe_();
  void scan_();
  void scan_hub_(int idx);
  void handle_command_(const Command &cmd);
  void publish_snapshot_();

  Config config_;
  std::vector<WatchedPort *> watched_;
  TaskHandle_t task_{nullptr};
  QueueHandle_t queue_{nullptr};
  SemaphoreHandle_t xfer_sem_{nullptr};
  SemaphoreHandle_t snapshot_lock_{nullptr};
  std::atomic<uint32_t> generation_{0};

  void *port_hdl_{nullptr};
  void *pipe_hdl_{nullptr};
  void *urb_{nullptr};
  bool root_connected_{false};   // a device is attached to the root port
  uint8_t root_enum_tries_{0};   // failed enumerations since it attached
  TickType_t root_retry_at_{0};  // earliest tick of the next attempt

  Node *nodes_{nullptr};  // MAX_DEVICES entries
  bool addr_used_[128]{};
};

}  // namespace esphome::uhubctl

#endif  // USE_ESP32
