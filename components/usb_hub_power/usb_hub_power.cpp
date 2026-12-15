#ifdef USE_ESP32

#include "usb_hub_power.h"

#include <cstddef>
#include <cstring>

#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

namespace esphome::usb_hub_power {

static const char *const TAG = "usb_hub_power";

static PortEntry *new_entry(std::vector<PortEntry *> &ports, bool default_on) {
  auto *e = new PortEntry();  // NOLINT(cppcoreguidelines-owning-memory): lives for the program's lifetime
  e->desired_on.store(default_on);
  e->timeout_id = ports.size();
  ports.push_back(e);
  return e;
}

PortEntry *UsbHubPowerComponent::get_port(const char *location, uint8_t port) {
  for (auto *e : this->ports_) {
    if (e->slot < 0 && e->port == port && strcmp(e->location, location) == 0)
      return e;
  }
  auto *e = new_entry(this->ports_, this->config_.default_port_power);
  snprintf(e->location, sizeof(e->location), "%s", location);
  e->port = port;
  return e;
}

void UsbHubPowerComponent::set_slot_count(uint16_t count) {
  for (uint16_t i = this->slots_.size(); i < count && i < MAX_SLOTS; i++) {
    auto *e = new_entry(this->ports_, this->config_.default_port_power);
    e->slot = i;
    this->slots_.push_back(e);
  }
}

PortEntry *UsbHubPowerComponent::get_slot(uint16_t index) {
  return index < this->slots_.size() ? this->slots_[index] : nullptr;
}

void UsbHubPowerComponent::set_slot_order(uint16_t index, const char *location, uint8_t port) {
  PortEntry *e = this->get_slot(index);
  if (e == nullptr)
    return;
  snprintf(e->location, sizeof(e->location), "%s", location);
  e->port = port;
  this->slots_fixed_ = true;
}

#ifdef USE_SWITCH
void UsbHubPowerComponent::add_switch(UsbHubPowerSwitch *sw, PortEntry *entry) {
  entry->power_switch = sw;
  sw->set_parent(this, entry);
}
#endif

bool UsbHubPowerComponent::saved_slots_valid_(const SavedSlots &saved) {
  if (saved.chip_rule != CHIPS_SAME_MODEL && saved.chip_rule != CHIPS_ANY_HUB)
    return false;
  for (size_t i = 0; i < saved.count; i++) {
    const SlotLocation &slot = saved.slots[i];
    if (memchr(slot.location, '\0', LOC_LEN) == nullptr || slot.location[0] < '1' || slot.location[0] > '9' ||
        slot.port == 0)
      return false;
  }
  return true;
}

void UsbHubPowerComponent::setup() {
#ifdef USE_SWITCH
  // Restore switch states first: they decide how the hub ports are powered on attach.
  for (auto *e : this->ports_) {
    if (e->power_switch != nullptr)
      e->power_switch->restore(this->config_.default_port_power);
  }
#endif
  if (!this->slots_.empty()) {
    uint32_t root_id = 0;
    ChipRule rule = CHIPS_SAME_MODEL;
    if (!this->slots_fixed_) {
      // Keyed by the slot count: a different `ports:` value does not reuse an old mapping. The key keeps
      // the component's earlier name (usbhub), so mappings saved before the rename stay valid.
      this->slots_pref_ =
          global_preferences->make_preference<SavedSlots>(fnv1_hash("usbhub_slots") ^ this->slots_.size(), true);
      // Restore the learned mapping, so ports get their switch state as soon as the hub appears.
      SavedSlots saved{};
      bool loaded = this->slots_pref_.load(&saved) && saved.count == this->slots_.size();
      if (loaded && !saved_slots_valid_(saved)) {
        // The first automatic-mode build saved {root_id, count, slots} without chip_rule: the same size,
        // so it loads, but the slots start one byte earlier. Move them into place; that build only knew
        // CHIPS_SAME_MODEL.
        static_assert(sizeof(SavedSlots) >= offsetof(SavedSlots, chip_rule) + sizeof(saved.slots), "layout");
        memmove(saved.slots, &saved.chip_rule, sizeof(saved.slots));
        saved.chip_rule = CHIPS_SAME_MODEL;
        loaded = saved_slots_valid_(saved);
        ESP_LOGD(TAG, "Saved port mapping in the older format: %s", loaded ? "converted" : "ignored");
      }
      if (loaded) {
        for (size_t i = 0; i < this->slots_.size(); i++) {
          memcpy(this->slots_[i]->location, saved.slots[i].location, LOC_LEN);
          this->slots_[i]->location[LOC_LEN - 1] = '\0';
          this->slots_[i]->port = saved.slots[i].port;
        }
        root_id = saved.root_id;
        rule = saved.chip_rule == CHIPS_ANY_HUB ? CHIPS_ANY_HUB : CHIPS_SAME_MODEL;
      }
    }
    std::vector<WatchedPort *> slots(this->slots_.begin(), this->slots_.end());
    this->bus_.set_slots(std::move(slots), this->slots_fixed_, root_id, rule);
  }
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

void UsbHubPowerComponent::loop() {
  std::vector<SlotLocation> learned;
  uint32_t root_id;
  ChipRule rule;
  if (this->bus_.take_learned_mapping(&learned, &root_id, &rule)) {
    auto *saved = new SavedSlots{};  // ~1.6 kB, keep it off the loop task's stack
    saved->root_id = root_id;
    saved->count = learned.size();
    saved->chip_rule = rule;
    for (size_t i = 0; i < learned.size() && i < MAX_SLOTS; i++)
      saved->slots[i] = learned[i];
    // Written to flash with ESPHome's next preference flush; if it is lost, the same mapping is
    // learned again on the next boot.
    this->slots_pref_.save(saved);
    delete saved;
    ESP_LOGI(TAG, "Saved the port mapping (hub %04" PRIx32 ":%04" PRIx32 ")", root_id >> 16, root_id & 0xFFFF);
  }

  this->log_report_piece_();

  uint32_t topo = this->bus_.topology_generation();
  if (topo != this->last_topology_generation_) {
    this->last_topology_generation_ = topo;
    this->log_report_(false);
  }

  uint32_t gen = this->bus_.generation();
  if (gen == this->last_generation_)
    return;
  this->last_generation_ = gen;
  for (auto *e : this->ports_)
    this->publish_entry_(e);
}

void UsbHubPowerComponent::publish_entry_(PortEntry *e) {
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
    const char *text;
    if (!present) {
      char location[LOC_LEN];
      uint8_t port;
      this->bus_.read_location(e, location, &port);
      text = location[0] == '\0' ? "not mapped" : "hub not found";
    } else {
      text = !(status & PORT_STAT_POWER)       ? "off"
             : device[0] != '\0'               ? device
             : (status & PORT_STAT_CONNECTION) ? "connected"
                                               : "empty";
    }
    if (e->device_sensor->get_state() != text)
      e->device_sensor->publish_state(text);
  }
#endif
}

void UsbHubPowerComponent::describe_(const PortEntry *entry, char *out, size_t len) {
  char location[LOC_LEN];
  uint8_t port;
  this->bus_.read_location(entry, location, &port);
  int n = 0;
  if (entry->slot >= 0)
    n = snprintf(out, len, "slot %d ", entry->slot + 1);
  if (location[0] == '\0') {
    snprintf(out + n, len - n, "(not mapped)");
  } else {
    snprintf(out + n, len - n, "hub %s port %u", location, port);
  }
}

void UsbHubPowerComponent::set_power(PortEntry *entry, bool on) {
  if (entry == nullptr)
    return;
  this->cancel_timeout(entry->timeout_id);  // a pending power cycle must not undo this
  this->bus_.request_power(entry, on);
}

void UsbHubPowerComponent::power_cycle(PortEntry *entry, uint32_t off_ms) {
  if (entry == nullptr)
    return;
  char what[64];
  this->describe_(entry, what, sizeof(what));
  if (!entry->desired_on.load()) {
    ESP_LOGI(TAG, "%s is switched off: not power cycling", what);
    return;
  }
  ESP_LOGI(TAG, "Power cycling %s (%" PRIu32 " ms off)", what, off_ms);
  // Transient requests: the requested state (switch and its saved restore state) stays as it is.
  this->bus_.request_power(entry, false, true);
  // One timeout per port: pressing again restarts the off time. set_power() cancels it.
  this->set_timeout(entry->timeout_id, off_ms, [this, entry]() { this->bus_.request_power(entry, true, true); });
}

void UsbHubPowerComponent::relearn() {
  if (this->slots_.empty())
    return;
  if (!this->slots_fixed_) {
    SavedSlots *empty = new SavedSlots{};
    this->slots_pref_.save(empty);
    delete empty;
  }
  this->bus_.request_relearn();
}

// The topology report is longer than one log message: it is logged in pieces that fit the logger
// buffer, one per loop() call. Each piece starts on a new line, so only its first line carries the
// log prefix.
void UsbHubPowerComponent::log_report_(bool config_level) {
  std::string report = this->bus_.topology_report();
  if (report.empty()) {
    if (config_level)
      ESP_LOGCONFIG(TAG, "  USB topology: not scanned yet");
    return;
  }
  this->report_out_ = std::move(report);
  this->report_pos_ = 0;
  this->hint_logged_ = false;
  this->report_config_level_ = config_level;
}

void UsbHubPowerComponent::log_report_piece_() {
  const std::string &report = this->report_out_;
  if (this->report_pos_ >= report.size()) {
    if (!report.empty())
      this->report_out_ = std::string();  // done: free it
    return;
  }
#ifdef ESPHOME_LOGGER_TX_BUFFER_SIZE
  const size_t max_piece = ESPHOME_LOGGER_TX_BUFFER_SIZE > 160 ? ESPHOME_LOGGER_TX_BUFFER_SIZE - 96 : 64;
#else
  const size_t max_piece = 400;
#endif
  // Skip section breaks; a config block (between breaks) that does not fit in one piece gets a hint.
  while (this->report_pos_ < report.size() && report[this->report_pos_] == REPORT_BREAK) {
    this->report_pos_++;
    size_t block_end = report.find(REPORT_BREAK, this->report_pos_);
    if (block_end != std::string::npos && block_end - this->report_pos_ > max_piece && !this->hint_logged_) {
      ESP_LOGW(TAG, "The config below is longer than one log message, so log prefixes split it: drop the "
                    "[I][usb_hub_power] lines when copying, or set 'logger: tx_buffer_size: 2048'");
      this->hint_logged_ = true;
    }
  }
  if (this->report_pos_ >= report.size())
    return;
  const size_t start = this->report_pos_;
  size_t limit = report.find(REPORT_BREAK, start);
  if (limit == std::string::npos)
    limit = report.size();
  size_t end = start;
  // Whole lines, as many as fit, up to the next section break.
  while (end < limit) {
    size_t nl = report.find('\n', end);
    size_t next = (nl == std::string::npos || nl >= limit) ? limit : nl + 1;
    if (next - start > max_piece && end > start)
      break;
    end = next;
  }
  int len = static_cast<int>(end - start);
  if (len > 0 && report[end - 1] == '\n')
    len--;  // the logger ends the message with its own newline
  if (this->report_config_level_) {
    ESP_LOGCONFIG(TAG, "\n%.*s", len, report.c_str() + start);
  } else {
    ESP_LOGI(TAG, "\n%.*s", len, report.c_str() + start);
  }
  this->report_pos_ = end;
}

void UsbHubPowerComponent::dump_config() {
  ESP_LOGCONFIG(TAG,
                "usb_hub_power:\n"
                "  Scan interval: %" PRIu32 " ms\n"
                "  Control timeout: %" PRIu32 " ms\n"
                "  Configure devices: %s\n"
                "  Default port power: %s",
                this->config_.scan_interval_ms, this->config_.ctrl_timeout_ms, YESNO(this->config_.configure_devices),
                YESNO(this->config_.default_port_power));
  if (!this->slots_.empty()) {
    ESP_LOGCONFIG(TAG, "  Automatic mode: %u ports, mapping %s", static_cast<unsigned>(this->slots_.size()),
                  this->slots_fixed_ ? "set in YAML (order)" : "learned automatically");
  }
  for (auto *e : this->ports_) {
    if (e->slot < 0)
      ESP_LOGCONFIG(TAG, "  Port: hub %s port %u", e->location, e->port);
  }
  if (this->failed_start_) {
    ESP_LOGE(TAG, "  USB host failed to start");
    return;
  }
  this->log_report_(true);
}

#ifdef USE_SWITCH
void UsbHubPowerSwitch::write_state(bool state) {
  this->parent_->set_power(this->entry_, state);
  this->publish_state(state);
}
#endif

}  // namespace esphome::usb_hub_power

#endif  // USE_ESP32
