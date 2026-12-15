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

namespace esphome::usb_hub_power {

static constexpr int MAX_PORTS = 14;  // uhubctl's limit
static constexpr int MAX_DEVICES = 32;
static constexpr size_t DESC_LEN = 256;
static constexpr size_t LOC_LEN = 32;       // "1-1.2.3.4.5.6" and the terminator, with room to spare
static constexpr int MAX_SLOTS = 48;        // automatic mode: ports of the hub
static constexpr char REPORT_BREAK = '\f';  // topology report: start a new log message here

// wPortStatus bits (USB 2.0 Table 11-21)
static constexpr uint16_t PORT_STAT_CONNECTION = 0x0001;
static constexpr uint16_t PORT_STAT_ENABLE = 0x0002;
static constexpr uint16_t PORT_STAT_SUSPEND = 0x0004;
static constexpr uint16_t PORT_STAT_OVERCURRENT = 0x0008;
static constexpr uint16_t PORT_STAT_RESET = 0x0010;
static constexpr uint16_t PORT_STAT_POWER = 0x0100;
static constexpr uint16_t PORT_STAT_LOW_SPEED = 0x0200;
static constexpr uint16_t PORT_STAT_HIGH_SPEED = 0x0400;

/// A hub port that entities refer to, by uhubctl location ("1-1.3") and port number.
/// Owned by UsbHubPowerComponent; the bus task fills the state fields under the snapshot lock.
struct WatchedPort {
  // Fixed before start() for ports from YAML. For automatic-mode slots the bus task writes them
  // under the snapshot lock when it maps the slot ("" = not mapped yet).
  char location[LOC_LEN]{};
  uint8_t port{0};
  int16_t slot{-1};                    // automatic-mode slot index, -1 = port from YAML
  std::atomic<bool> desired_on{true};  // power state to apply when the hub (re)appears
  // Written by the bus task, read by the main loop, guarded by UsbBus::snapshot_lock_.
  bool hub_present{false};
  bool mapped{false};  // location was set when last published ("not mapped" vs "hub not found")
  uint16_t status{0};
  char device[DESC_LEN]{};  // description of the device on the port, "" if none or not enumerated
};

/// Which hubs below the hub on the ESP32's port count as its own chips (multi-port hubs are
/// several hub chips in one case) rather than hubs plugged into it.
enum ChipRule : uint8_t {
  CHIPS_SAME_MODEL = 0,  // hubs of the same vid:pid as the first chip
  CHIPS_ANY_HUB = 1,     // every hub (chips of different models)
};

/// A learned automatic-mode slot: where it is on the hub.
struct SlotLocation {
  char location[LOC_LEN];
  uint8_t port;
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

  /// Automatic mode, before start(): the slots in order (also in `watched`). Slots that already
  /// have a location are mapped: `fixed` (from YAML `order:`) or restored from flash, learned on a
  /// hub whose first chip is `root_id` (vid << 16 | pid, 0 = unknown).
  /// A restored mapping is checked against the hub once it has settled, and learned again if it
  /// does not match (another hub with the same chip).
  void set_slots(std::vector<WatchedPort *> slots, bool fixed, uint32_t root_id, ChipRule rule);
  /// Forget the slot mapping and learn it again once the hub has settled. Safe from any task.
  void request_relearn();
  /// After a newly learned mapping: copy it out (true once per learn). Main loop only.
  bool take_learned_mapping(std::vector<SlotLocation> *out, uint32_t *root_id, ChipRule *rule);
  /// Incremented when the topology report changes in a way worth logging (hubs or mapping).
  uint32_t topology_generation() const { return this->topology_generation_.load(); }
  /// Copy of the topology report: the hub tree and the config for it.
  std::string topology_report();

  /// Queue a power change. Safe from any task. A transient change (power cycle) does not
  /// update the state applied when the hub (re)appears.
  void request_power(WatchedPort *port, bool on, bool transient = false);

  /// Incremented whenever the snapshot (any WatchedPort state) changes.
  uint32_t generation() const { return this->generation_.load(); }
  /// Copy a WatchedPort's state under the snapshot lock.
  void read(const WatchedPort *port, bool *hub_present, uint16_t *status, char *device, size_t len);
  /// Copy a port's location under the snapshot lock ("" = automatic slot not mapped).
  void read_location(const WatchedPort *port, char *location, uint8_t *port_number);

  bool is_running() const { return this->task_ != nullptr; }

  /// Command queue item; the root port ISR also queues one (ROOT_EVENT) to wake the task.
  struct Command {
    enum Type : uint8_t { ROOT_EVENT, SET_POWER, RELEARN } type;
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

  // Topology and automatic mode.
  uint32_t node_id_(int idx) const;
  bool is_chip_(int idx) const;
  int root_node_() const;
  void collect_ports_(int hub, std::vector<SlotLocation> *out, bool stop_at_slots = false) const;
  bool is_slot_(const char *location, uint8_t port) const;
  void topology_changed_(bool hubs);
  void settle_();
  void learn_slots_();
  void clear_slots_();
  bool verify_slots_();
  void power_on_unwatched_();
  void power_off_after_failed_learn_();
  void build_report_();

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
  // Automatic mode.
  std::vector<WatchedPort *> slots_;
  bool slots_fixed_{false};
  bool slots_mapped_{false};
  bool slots_verified_{false};  // the mapping matches the attached hub
  // Ports clear_slots_() powered on so learning sees the whole hub; off again if learning fails.
  std::vector<SlotLocation> powered_for_learning_;
  uint32_t slots_root_id_{0};             // under snapshot_lock_ (read by take_learned_mapping)
  ChipRule chip_rule_{CHIPS_SAME_MODEL};  // under snapshot_lock_ like slots_root_id_
  bool learned_pending_{false};           // a new mapping for take_learned_mapping(), under snapshot_lock_
  // Topology changes are reported once the tree has been quiet for a while.
  bool topo_dirty_{false};
  bool topo_hubs_changed_{false};
  TickType_t topo_changed_at_{0};
  std::string report_;  // under snapshot_lock_
  std::atomic<uint32_t> topology_generation_{0};

  bool root_connected_{false};   // a device is attached to the root port
  uint8_t root_enum_tries_{0};   // failed enumerations since it attached
  TickType_t root_retry_at_{0};  // earliest tick of the next attempt

  Node *nodes_{nullptr};  // MAX_DEVICES entries
  bool addr_used_[128]{};
};

}  // namespace esphome::usb_hub_power

#endif  // USE_ESP32
