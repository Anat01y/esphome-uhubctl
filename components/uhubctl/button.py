import esphome.codegen as cg
from esphome.components import button
import esphome.config_validation as cv
from esphome.const import CONF_PORT, DEVICE_CLASS_RESTART

from . import CONF_LOCATION, CONF_UHUBCTL_ID, PORT_SCHEMA, uhubctl_ns

CONF_OFF_TIME = "off_time"

UhubctlCycleButton = uhubctl_ns.class_("UhubctlCycleButton", button.Button)

# Power-cycles the port: off, wait off_time, on (uhubctl -a cycle).
CONFIG_SCHEMA = (
    button.button_schema(
        UhubctlCycleButton,
        device_class=DEVICE_CLASS_RESTART,
        icon="mdi:restart",
    )
    .extend(PORT_SCHEMA)
    .extend(
        {
            cv.Optional(
                CONF_OFF_TIME, default="2s"
            ): cv.positive_time_period_milliseconds,
        }
    )
)


async def to_code(config):
    var = await button.new_button(config)
    hub = await cg.get_variable(config[CONF_UHUBCTL_ID])
    cg.add(var.set_port(hub, config[CONF_LOCATION], config[CONF_PORT]))
    cg.add(var.set_off_time(config[CONF_OFF_TIME]))
