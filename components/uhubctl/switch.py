import esphome.codegen as cg
from esphome.components import switch
from esphome.const import CONF_PORT

from . import CONF_LOCATION, CONF_UHUBCTL_ID, PORT_SCHEMA, uhubctl_ns

UhubctlSwitch = uhubctl_ns.class_("UhubctlSwitch", switch.Switch)

CONFIG_SCHEMA = switch.switch_schema(
    UhubctlSwitch,
    default_restore_mode="RESTORE_DEFAULT_ON",
    icon="mdi:usb-port",
).extend(PORT_SCHEMA)


async def to_code(config):
    var = await switch.new_switch(config)
    hub = await cg.get_variable(config[CONF_UHUBCTL_ID])
    cg.add(hub.register_switch(var, config[CONF_LOCATION], config[CONF_PORT]))
