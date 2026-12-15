"""usb_hub_power for ESPHome: per-port power control of USB hubs on the ESP32-S2/S3 USB OTG port.

Port of https://github.com/mvp/uhubctl (GPL-2.0). See README.md.
"""

import re

import esphome.codegen as cg
from esphome.components import binary_sensor, button, switch, text_sensor
from esphome.components.esp32 import (
    VARIANT_ESP32S2,
    VARIANT_ESP32S3,
    idf_version,
    only_on_variant,
)
import esphome.config_validation as cv
from esphome.const import (
    CONF_ID,
    CONF_NAME,
    CONF_PORT,
    DEVICE_CLASS_PLUG,
    DEVICE_CLASS_RESTART,
    ENTITY_CATEGORY_CONFIG,
    ENTITY_CATEGORY_DIAGNOSTIC,
)
import esphome.final_validate as fv

CODEOWNERS = ["@Anat01y"]
DEPENDENCIES = ["esp32"]
# Automatic mode creates entities of these platforms.
AUTO_LOAD = ["switch", "binary_sensor", "text_sensor", "button"]
# Both drive the USB OTG controller.
CONFLICTS_WITH = ["usb_host"]

DOMAIN = "usb_hub_power"

CONF_USB_HUB_POWER_ID = "usb_hub_power_id"
CONF_LOCATION = "location"
CONF_SCAN_INTERVAL = "scan_interval"
CONF_CONTROL_TIMEOUT = "control_timeout"
CONF_CONFIGURE_DEVICES = "configure_devices"
CONF_DEFAULT_PORT_POWER = "default_port_power"
CONF_PORTS = "ports"
CONF_ORDER = "order"
CONF_OFF_TIME = "off_time"
# Generated in automatic mode (not user options).
CONF_SLOTS = "_slots"
CONF_RELEARN = "_relearn"
MAX_SLOTS = 48  # usb_bus.h

usb_hub_power_ns = cg.esphome_ns.namespace("usb_hub_power")
UsbHubPowerComponent = usb_hub_power_ns.class_("UsbHubPowerComponent", cg.Component)
UsbHubPowerSwitch = usb_hub_power_ns.class_("UsbHubPowerSwitch", switch.Switch)
UsbHubPowerCycleButton = usb_hub_power_ns.class_(
    "UsbHubPowerCycleButton", button.Button
)
UsbHubPowerRelearnButton = usb_hub_power_ns.class_(
    "UsbHubPowerRelearnButton", button.Button
)

# Entity schemas, shared by the platforms (manual mode) and the generated entities (automatic mode).
POWER_SWITCH_SCHEMA = switch.switch_schema(
    UsbHubPowerSwitch, default_restore_mode="RESTORE_DEFAULT_ON", icon="mdi:usb-port"
)
CONNECTED_SENSOR_SCHEMA = binary_sensor.binary_sensor_schema(
    device_class=DEVICE_CLASS_PLUG
)
DEVICE_SENSOR_SCHEMA = text_sensor.text_sensor_schema(
    icon="mdi:usb", entity_category=ENTITY_CATEGORY_DIAGNOSTIC
)
CYCLE_BUTTON_SCHEMA = button.button_schema(
    UsbHubPowerCycleButton, device_class=DEVICE_CLASS_RESTART, icon="mdi:restart"
)
RELEARN_BUTTON_SCHEMA = button.button_schema(
    UsbHubPowerRelearnButton, entity_category=ENTITY_CATEGORY_CONFIG, icon="mdi:refresh"
)

_LOCATION_RE = re.compile(r"1-\d+(\.\d+){0,5}")


def validate_location(value):
    """A uhubctl hub location: 1-1 is the hub on the OTG port, 1-1.3 the hub on its port 3, ..."""
    value = cv.string_strict(value)
    if not _LOCATION_RE.fullmatch(value):
        raise cv.Invalid(
            f"Invalid hub location '{value}': use the uhubctl format, e.g. '1-1' for the hub "
            "on the USB port or '1-1.3' for a hub on its port 3"
        )
    return value


_PORT_REF_RE = re.compile(r"(1-\d+(?:\.\d+){0,5}):(\d+)")


def validate_port_ref(value):
    """'1-1.3:2': port 2 of hub 1-1.3."""
    value = cv.string_strict(value)
    match = _PORT_REF_RE.fullmatch(value)
    if not match or not 1 <= int(match.group(2)) <= 14:
        raise cv.Invalid(
            f"Invalid port '{value}': use location:port, e.g. '1-1.3:2' for port 2 of hub 1-1.3"
        )
    return value


def _generate_slots(config):
    """Automatic mode: validated configs for each port's entities, numbered from 1."""
    if CONF_PORTS not in config:
        if CONF_ORDER in config:
            raise cv.Invalid("'order' needs 'ports'", path=[CONF_ORDER])
        return config
    count = config[CONF_PORTS]
    order = config.get(CONF_ORDER)
    if order is not None:
        if len(order) != count:
            raise cv.Invalid(
                f"'order' lists {len(order)} ports, 'ports' is {count}",
                path=[CONF_ORDER],
            )
        if len(set(order)) != len(order):
            raise cv.Invalid("'order' lists a port twice", path=[CONF_ORDER])
    width = 2 if count >= 10 else 1
    slots = []
    for i in range(count):
        num = f"{i + 1:0{width}d}"
        slots.append(
            {
                "power": POWER_SWITCH_SCHEMA(
                    {CONF_ID: f"usb_{num}_power", CONF_NAME: f"USB {num} power"}
                ),
                "connected": CONNECTED_SENSOR_SCHEMA(
                    {CONF_ID: f"usb_{num}_connected", CONF_NAME: f"USB {num} connected"}
                ),
                "device": DEVICE_SENSOR_SCHEMA(
                    {CONF_ID: f"usb_{num}_device", CONF_NAME: f"USB {num} device"}
                ),
                "cycle": CYCLE_BUTTON_SCHEMA(
                    {
                        CONF_ID: f"usb_{num}_power_cycle",
                        CONF_NAME: f"USB {num} power cycle",
                    }
                ),
            }
        )
    config[CONF_SLOTS] = slots
    if order is None:
        config[CONF_RELEARN] = RELEARN_BUTTON_SCHEMA(
            {CONF_ID: "usb_hub_power_relearn", CONF_NAME: "Re-learn port mapping"}
        )
    return config


# Shared by all platforms: which hub port an entity belongs to.
PORT_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_USB_HUB_POWER_ID): cv.use_id(UsbHubPowerComponent),
        cv.Required(CONF_LOCATION): validate_location,
        cv.Required(CONF_PORT): cv.int_range(min=1, max=14),
    }
)


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(UsbHubPowerComponent),
            cv.Optional(CONF_SCAN_INTERVAL, default="500ms"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(min=cv.TimePeriod(milliseconds=100)),
            ),
            cv.Optional(CONF_CONTROL_TIMEOUT, default="500ms"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(min=cv.TimePeriod(milliseconds=50)),
            ),
            cv.Optional(CONF_CONFIGURE_DEVICES, default=True): cv.boolean,
            cv.Optional(CONF_DEFAULT_PORT_POWER, default=True): cv.boolean,
            # Automatic mode: entities for this many hub ports, mapped at runtime.
            cv.Optional(CONF_PORTS): cv.int_range(min=1, max=MAX_SLOTS),
            # Optional fixed mapping instead of the learned one: slot 1 first.
            cv.Optional(CONF_ORDER): cv.ensure_list(validate_port_ref),
            cv.Optional(
                CONF_OFF_TIME, default="2s"
            ): cv.positive_time_period_milliseconds,
        }
    ).extend(cv.COMPONENT_SCHEMA),
    _generate_slots,
    only_on_variant(supported=[VARIANT_ESP32S2, VARIANT_ESP32S3]),
    cv.only_with_framework("esp-idf"),
)


def _final_validate(config):
    # The HCD is a private ESP-IDF API; the bundled headers come from ESP-IDF 5.5.6.
    version = idf_version()
    if not cv.Version(5, 5, 6) <= version < cv.Version(5, 6, 0):
        raise cv.Invalid(
            f"usb_hub_power needs ESP-IDF 5.5.6 or a later 5.5.x release (got {version}). "
            "Set esp32: framework: version to a 5.5.x release, or use ESPHome's recommended version."
        )
    # The internal USB PHY is shared by USB-Serial-JTAG and USB OTG; OTG takes it over in host mode.
    logger = fv.full_config.get().get("logger", {})
    hardware_uart = logger.get("hardware_uart")
    if hardware_uart in ("USB_SERIAL_JTAG", "USB_CDC") and logger.get("baud_rate") != 0:
        raise cv.Invalid(
            "usb_hub_power uses the USB OTG port in host mode, so the logger cannot use the "
            "built-in USB port. Set 'logger: hardware_uart: UART0' (or 'baud_rate: 0')."
        )
    return config


FINAL_VALIDATE_SCHEMA = _final_validate


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    cg.add(var.set_scan_interval(config[CONF_SCAN_INTERVAL]))
    cg.add(var.set_control_timeout(config[CONF_CONTROL_TIMEOUT]))
    cg.add(var.set_configure_devices(config[CONF_CONFIGURE_DEVICES]))
    cg.add(var.set_default_port_power(config[CONF_DEFAULT_PORT_POWER]))

    if CONF_PORTS not in config:
        return
    cg.add(var.set_slot_count(config[CONF_PORTS]))
    for index, ref in enumerate(config.get(CONF_ORDER, [])):
        location, port = ref.split(":")
        cg.add(var.set_slot_order(index, location, int(port)))
    for index, slot in enumerate(config[CONF_SLOTS]):
        entry = var.get_slot(index)
        sw = await switch.new_switch(slot["power"])
        cg.add(var.add_switch(sw, entry))
        sens = await binary_sensor.new_binary_sensor(slot["connected"])
        cg.add(var.add_connected_sensor(sens, entry))
        text = await text_sensor.new_text_sensor(slot["device"])
        cg.add(var.add_device_sensor(text, entry))
        btn = await button.new_button(slot["cycle"])
        cg.add(btn.set_entry(var, entry))
        cg.add(btn.set_off_time(config[CONF_OFF_TIME]))
    if CONF_RELEARN in config:
        btn = await button.new_button(config[CONF_RELEARN])
        cg.add(btn.set_parent(var))
