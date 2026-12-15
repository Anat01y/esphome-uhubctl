#pragma once

#ifdef USE_ESP32

#include <string>
#include <vector>

#include "esphome/core/component.h"
#include "esphome/core/defines.h"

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

namespace esphome::uhubctl {

class UhubctlComponent;

#ifdef USE_SWITCH
class UhubctlSwitch;
#endif

/// One hub port referenced from YAML, with the entities attached to it.
struct PortEntry : WatchedPort {
  uint32_t timeout_id{0};  // scheduler id for this port's power cycle
  bool cycling{false};     // power cycle in progress: keep the switch at its saved state
#ifdef USE_SWITCH
  UhubctlSwitch *power_switch{nullptr};
#endif
#ifdef USE_BINARY_SENSOR
  binary_sensor::BinarySensor *connected_sensor{nullptr};
#endif
#ifdef USE_TEXT_SENSOR
  text_sensor::TextSensor *device_sensor{nullptr};
#endif
};

/// Controls per-port power of USB hubs on the ESP32-S2/S3 OTG port, like uhubctl.
class UhubctlComponent : public Component {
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

#ifdef USE_SWITCH
  void register_switch(UhubctlSwitch *sw, const char *location, uint8_t port);
#endif
#ifdef USE_BINARY_SENSOR
  void register_connected_sensor(binary_sensor::BinarySensor *sens, const char *location, uint8_t port);
#endif
#ifdef USE_TEXT_SENSOR
  void register_device_sensor(text_sensor::TextSensor *sens, const char *location, uint8_t port);
#endif
  PortEntry *get_port(const char *location, uint8_t port);

  /// Switch a port on or off. Safe to call before setup(): the state is applied when the hub appears.
  void set_power(PortEntry *entry, bool on);
  /// Turn a port off, then on again after `off_ms`.
  void power_cycle(PortEntry *entry, uint32_t off_ms);

 protected:
  void publish_entry_(PortEntry *entry);

  UsbBus::Config config_;
  UsbBus bus_;
  std::vector<PortEntry *> ports_;
  uint32_t last_generation_{0};
  bool failed_start_{false};
};

#ifdef USE_SWITCH
class UhubctlSwitch : public switch_::Switch {
 public:
  void set_parent(UhubctlComponent *parent, PortEntry *entry) {
    this->parent_ = parent;
    this->entry_ = entry;
  }

 protected:
  void write_state(bool state) override;

  UhubctlComponent *parent_{nullptr};
  PortEntry *entry_{nullptr};
};
#endif

#ifdef USE_BUTTON
class UhubctlCycleButton : public button::Button {
 public:
  void set_port(UhubctlComponent *parent, const char *location, uint8_t port) {
    this->parent_ = parent;
    this->entry_ = parent->get_port(location, port);
  }
  void set_off_time(uint32_t ms) { this->off_time_ms_ = ms; }

 protected:
  void press_action() override { this->parent_->power_cycle(this->entry_, this->off_time_ms_); }

  UhubctlComponent *parent_{nullptr};
  PortEntry *entry_{nullptr};
  uint32_t off_time_ms_{2000};
};
#endif

}  // namespace esphome::uhubctl

#endif  // USE_ESP32
