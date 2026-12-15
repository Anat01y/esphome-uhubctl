#ifdef USE_ESP32

#include "uhubctl.h"

#include <cstring>

#include "esphome/core/log.h"

namespace esphome::uhubctl {

static const char *const TAG = "uhubctl";

PortEntry *UhubctlComponent::get_port(const char *location, uint8_t port) {
  for (auto *e : this->ports_) {
    if (e->port == port && e->location == location)
      return e;
  }
  auto *e = new PortEntry();  // NOLINT(cppcoreguidelines-owning-memory): lives for the program's lifetime
  e->location = location;
  e->port = port;
  e->desired_on.store(this->config_.default_port_power);
  e->timeout_id = this->ports_.size();
  this->ports_.push_back(e);
  return e;
}

#ifdef USE_SWITCH
void UhubctlComponent::register_switch(UhubctlSwitch *sw, const char *location, uint8_t port) {
  auto *e = this->get_port(location, port);
  e->power_switch = sw;
  sw->set_parent(this, e);
}
#endif
#ifdef USE_BINARY_SENSOR
void UhubctlComponent::register_connected_sensor(binary_sensor::BinarySensor *sens, const char *location,
                                                 uint8_t port) {
  this->get_port(location, port)->connected_sensor = sens;
}
#endif
#ifdef USE_TEXT_SENSOR
void UhubctlComponent::register_device_sensor(text_sensor::TextSensor *sens, const char *location, uint8_t port) {
  this->get_port(location, port)->device_sensor = sens;
}
#endif

void UhubctlComponent::setup() {
#ifdef USE_SWITCH
  // Restore switch states first: they decide how the hub ports are powered on attach.
  for (auto *e : this->ports_) {
    if (e->power_switch != nullptr)
      e->power_switch->restore(this->config_.default_port_power);
  }
#endif
  std::vector<WatchedPort *> watched(this->ports_.begin(), this->ports_.end());
  esp_err_t err = this->bus_.start(this->config_, std::move(watched));
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "Failed to start USB host: %s", esp_err_to_name(err));
    this->failed_start_ = true;
    this->mark_failed();
    return;
  }
  for (auto *e : this->ports_)
    this->publish_entry_(e);
}

void UhubctlComponent::loop() {
  uint32_t gen = this->bus_.generation();
  if (gen == this->last_generation_)
    return;
  this->last_generation_ = gen;
  for (auto *e : this->ports_)
    this->publish_entry_(e);
}

void UhubctlComponent::publish_entry_(PortEntry *e) {
  bool present;
  uint16_t status;
  char device[DESC_LEN];
  this->bus_.read(e, &present, &status, device, sizeof(device));
  bool connected = present && (status & PORT_STAT_CONNECTION) && (status & PORT_STAT_POWER);
  (void) connected;

  // The switch is not published here: it shows the requested power (published by write_state), so a
  // power cut the user did not ask for (hub over-current protection, a failed read) never becomes
  // its saved restore state. The actual power is visible in the connected / device sensors.
#ifdef USE_BINARY_SENSOR
  if (e->connected_sensor != nullptr)
    e->connected_sensor->publish_state(connected);
#endif
#ifdef USE_TEXT_SENSOR
  if (e->device_sensor != nullptr) {
    const char *text = !present                          ? "hub not found"
                       : !(status & PORT_STAT_POWER)     ? "off"
                       : device[0] != '\0'               ? device
                       : (status & PORT_STAT_CONNECTION) ? "connected"
                                                         : "empty";
    if (e->device_sensor->get_state() != text)
      e->device_sensor->publish_state(text);
  }
#endif
}

void UhubctlComponent::set_power(PortEntry *entry, bool on) {
  if (entry == nullptr)
    return;
  this->cancel_timeout(entry->timeout_id);  // a pending power cycle must not undo this
  this->bus_.request_power(entry, on);
}

void UhubctlComponent::power_cycle(PortEntry *entry, uint32_t off_ms) {
  if (entry == nullptr)
    return;
  if (!entry->desired_on.load()) {
    ESP_LOGI(TAG, "Hub %s port %u is switched off: not power cycling", entry->location.c_str(), entry->port);
    return;
  }
  ESP_LOGI(TAG, "Power cycling hub %s port %u (%" PRIu32 " ms off)", entry->location.c_str(), entry->port, off_ms);
  // Transient requests: the requested state (switch and its saved restore state) stays as it is.
  this->bus_.request_power(entry, false, true);
  // One timeout per port: pressing again restarts the off time. set_power() cancels it.
  this->set_timeout(entry->timeout_id, off_ms, [this, entry]() { this->bus_.request_power(entry, true, true); });
}

void UhubctlComponent::dump_config() {
  ESP_LOGCONFIG(TAG,
                "uhubctl:\n"
                "  Scan interval: %" PRIu32 " ms\n"
                "  Control timeout: %" PRIu32 " ms\n"
                "  Configure devices: %s\n"
                "  Default port power: %s",
                this->config_.scan_interval_ms, this->config_.ctrl_timeout_ms, YESNO(this->config_.configure_devices),
                YESNO(this->config_.default_port_power));
  for (auto *e : this->ports_)
    ESP_LOGCONFIG(TAG, "  Port: hub %s port %u", e->location.c_str(), e->port);
  if (this->failed_start_)
    ESP_LOGE(TAG, "  USB host failed to start");
}

#ifdef USE_SWITCH
void UhubctlSwitch::write_state(bool state) {
  this->parent_->set_power(this->entry_, state);
  this->publish_state(state);
}
#endif

}  // namespace esphome::uhubctl

#endif  // USE_ESP32
