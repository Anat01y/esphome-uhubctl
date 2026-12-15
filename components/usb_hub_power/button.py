import esphome.codegen as cg
from esphome.components import button
import esphome.config_validation as cv
from esphome.const import CONF_PORT

from . import (
    CONF_LOCATION,
    CONF_OFF_TIME,
    CONF_USB_HUB_POWER_ID,
    CYCLE_BUTTON_SCHEMA,
    PORT_SCHEMA,
)

# Power-cycles the port: off, wait off_time, on (uhubctl -a cycle).
CONFIG_SCHEMA = CYCLE_BUTTON_SCHEMA.extend(PORT_SCHEMA).extend(
    {
        cv.Optional(CONF_OFF_TIME, default="2s"): cv.positive_time_period_milliseconds,
    }
)


async def to_code(config):
    var = await button.new_button(config)
    hub = await cg.get_variable(config[CONF_USB_HUB_POWER_ID])
    cg.add(var.set_entry(hub, hub.get_port(config[CONF_LOCATION], config[CONF_PORT])))
    cg.add(var.set_off_time(config[CONF_OFF_TIME]))
