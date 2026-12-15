"""uhubctl for ESPHome: per-port power control of USB hubs on the ESP32-S2/S3 USB OTG port.

Port of https://github.com/mvp/uhubctl (GPL-2.0). See README.md.
"""

import re

import esphome.codegen as cg
from esphome.components.esp32 import (
    VARIANT_ESP32S2,
    VARIANT_ESP32S3,
    idf_version,
    only_on_variant,
)
import esphome.config_validation as cv
from esphome.const import CONF_ID, CONF_PORT
import esphome.final_validate as fv

CODEOWNERS = ["@Anat01y"]
DEPENDENCIES = ["esp32"]
# Both drive the USB OTG controller.
CONFLICTS_WITH = ["usb_host"]

DOMAIN = "uhubctl"

CONF_UHUBCTL_ID = "uhubctl_id"
CONF_LOCATION = "location"
CONF_SCAN_INTERVAL = "scan_interval"
CONF_CONTROL_TIMEOUT = "control_timeout"
CONF_CONFIGURE_DEVICES = "configure_devices"
CONF_DEFAULT_PORT_POWER = "default_port_power"

uhubctl_ns = cg.esphome_ns.namespace("uhubctl")
UhubctlComponent = uhubctl_ns.class_("UhubctlComponent", cg.Component)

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


# Shared by all platforms: which hub port an entity belongs to.
PORT_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_UHUBCTL_ID): cv.use_id(UhubctlComponent),
        cv.Required(CONF_LOCATION): validate_location,
        cv.Required(CONF_PORT): cv.int_range(min=1, max=14),
    }
)


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(UhubctlComponent),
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
        }
    ).extend(cv.COMPONENT_SCHEMA),
    only_on_variant(supported=[VARIANT_ESP32S2, VARIANT_ESP32S3]),
    cv.only_with_framework("esp-idf"),
)


def _final_validate(config):
    # The HCD is a private ESP-IDF API; the bundled headers come from ESP-IDF 5.5.6.
    version = idf_version()
    if not cv.Version(5, 5, 6) <= version < cv.Version(5, 6, 0):
        raise cv.Invalid(
            f"uhubctl needs ESP-IDF 5.5.6 or a later 5.5.x release (got {version}). "
            "Set esp32: framework: version to a 5.5.x release, or use ESPHome's recommended version."
        )
    # The internal USB PHY is shared by USB-Serial-JTAG and USB OTG; OTG takes it over in host mode.
    logger = fv.full_config.get().get("logger", {})
    hardware_uart = logger.get("hardware_uart")
    if hardware_uart in ("USB_SERIAL_JTAG", "USB_CDC") and logger.get("baud_rate") != 0:
        raise cv.Invalid(
            "uhubctl uses the USB OTG port in host mode, so the logger cannot use the "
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
