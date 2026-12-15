#pragma once

#ifdef USE_ESP32

#include <string>
#include <vector>

#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#include "esphome/core/preferences.h"

#include "usb_bus.h"

#ifdef USE_SWITCH
#include "esphome/components/switch/switch.h"
#endif
#ifdef USE_BINARY_SENSOR
#include "esphome/components/binary_sensor/binary_sensor.h"
#endif
#ifdef USE_TEXT_SENSOR
#include "esphome/components/text_sensor/text_sensor.h"
#endif
#ifdef USE_BUTTON
#include "esphome/components/button/button.h"
#endif

namespace esphome::usb_hub_power {

class UsbHubPowerComponent;

#ifdef USE_SWITCH
class UsbHubPowerSwitch;
#endif

/// One hub port with the entities attached to it: a port from YAML (location + port), or in
/// automatic mode a numbered slot that is mapped to a port at runtime.
struct PortEntry : WatchedPort {
  uint32_t timeout_id{0};  // scheduler id for this port's power cycle
#ifdef USE_SWITCH
  UsbHubPowerSwitch *power_switch{nullptr};
#endif
#ifdef USE_BINARY_SENSOR
  binary_sensor::BinarySensor *connected_sensor{nullptr};
#endif
#ifdef USE_TEXT_SENSOR
  text_sensor::TextSensor *device_sensor{nullptr};
#endif
};

/// Controls per-port power of USB hubs on the ESP32-S2/S3 OTG port, like uhubctl.
class UsbHubPowerComponent : public Component {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  // After DATA (default for entities) so switch restore has set the desired port states
  // before the bus starts and powers the hub ports.
  float get_setup_priority() const override { return setup_priority::LATE; }

  void set_scan_interval(uint32_t ms) { this->config_.scan_interval_ms = ms; }
  void set_control_timeout(uint32_t ms) { this->config_.ctrl_timeout_ms = ms; }
  void set_configure_devices(bool v) { this->config_.configure_devices = v; }
  void set_default_port_power(bool v) { this->config_.default_port_power = v; }

  /// Port from YAML, by location and port number.
  PortEntry *get_port(const char *location, uint8_t port);
  /// Automatic mode: create `count` slots (call once, before get_slot / set_slot_order).
  void set_slot_count(uint16_t count);
  /// Automatic-mode slot, 0-based.
  PortEntry *get_slot(uint16_t index);
  /// Automatic mode with `order:` in YAML: slot `index` is this port (fixed, not learned).
  void set_slot_order(uint16_t index, const char *location, uint8_t port);

#ifdef USE_SWITCH
  void add_switch(UsbHubPowerSwitch *sw, PortEntry *entry);
#endif
#ifdef USE_BINARY_SENSOR
  void add_connected_sensor(binary_sensor::BinarySensor *sens, PortEntry *entry) { entry->connected_sensor = sens; }
#endif
#ifdef USE_TEXT_SENSOR
  void add_device_sensor(text_sensor::TextSensor *sens, PortEntry *entry) { entry->device_sensor = sens; }
#endif

  /// Switch a port on or off. Safe to call before setup(): the state is applied when the hub appears.
  void set_power(PortEntry *entry, bool on);
  /// Turn a port off, then on again after `off_ms`.
  void power_cycle(PortEntry *entry, uint32_t off_ms);
  /// Automatic mode: forget the saved slot mapping and learn it again.
  void relearn();

 protected:
  /// Saved automatic-mode mapping.
  struct SavedSlots {
    uint32_t root_id;  // vid << 16 | pid of the hub's first chip
    uint16_t count;
    uint8_t chip_rule;  // ChipRule the mapping was learned with
    SlotLocation slots[MAX_SLOTS];
  };

  static bool saved_slots_valid_(const SavedSlots &saved);
  void publish_entry_(PortEntry *entry);
  void describe_(const PortEntry *entry, char *out, size_t len);
  void log_report_(bool config_level);
  void log_report_piece_();

  UsbBus::Config config_;
  UsbBus bus_;
  std::vector<PortEntry *> ports_;  // every entry, YAML ports and slots
  std::vector<PortEntry *> slots_;  // automatic mode, in slot order
  bool slots_fixed_{false};
  ESPPreferenceObject slots_pref_;  // automatic mode: the learned mapping, created once in setup()
  uint32_t last_generation_{0};
  uint32_t last_topology_generation_{0};
  // The report goes to the log one piece per loop() call: a long blocking log write stalls the loop.
  std::string report_out_;
  size_t report_pos_{0};
  bool report_config_level_{false};
  bool hint_logged_{false};
  bool failed_start_{false};
};

#ifdef USE_SWITCH
class UsbHubPowerSwitch : public switch_::Switch {
 public:
  void set_parent(UsbHubPowerComponent *parent, PortEntry *entry) {
    this->parent_ = parent;
    this->entry_ = entry;
  }

 protected:
  void write_state(bool state) override;

  UsbHubPowerComponent *parent_{nullptr};
  PortEntry *entry_{nullptr};
};
#endif

#ifdef USE_BUTTON
class UsbHubPowerCycleButton : public button::Button {
 public:
  void set_entry(UsbHubPowerComponent *parent, PortEntry *entry) {
    this->parent_ = parent;
    this->entry_ = entry;
  }
  void set_off_time(uint32_t ms) { this->off_time_ms_ = ms; }

 protected:
  void press_action() override { this->parent_->power_cycle(this->entry_, this->off_time_ms_); }

  UsbHubPowerComponent *parent_{nullptr};
  PortEntry *entry_{nullptr};
  uint32_t off_time_ms_{2000};
};

class UsbHubPowerRelearnButton : public button::Button {
 public:
  void set_parent(UsbHubPowerComponent *parent) { this->parent_ = parent; }

 protected:
  void press_action() override { this->parent_->relearn(); }

  UsbHubPowerComponent *parent_{nullptr};
};
#endif

}  // namespace esphome::usb_hub_power

#endif  // USE_ESP32
