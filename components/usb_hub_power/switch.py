import esphome.codegen as cg
from esphome.components import switch
from esphome.const import CONF_PORT

from . import CONF_LOCATION, CONF_USB_HUB_POWER_ID, PORT_SCHEMA, POWER_SWITCH_SCHEMA

CONFIG_SCHEMA = POWER_SWITCH_SCHEMA.extend(PORT_SCHEMA)


async def to_code(config):
    var = await switch.new_switch(config)
    hub = await cg.get_variable(config[CONF_USB_HUB_POWER_ID])
    cg.add(hub.add_switch(var, hub.get_port(config[CONF_LOCATION], config[CONF_PORT])))
