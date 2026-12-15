import esphome.codegen as cg
from esphome.components import text_sensor
from esphome.const import CONF_PORT, ENTITY_CATEGORY_DIAGNOSTIC

from . import CONF_LOCATION, CONF_UHUBCTL_ID, PORT_SCHEMA

# What is on the port: "<vid:pid> <manufacturer> <product> <serial>", or off/empty/connected.
CONFIG_SCHEMA = text_sensor.text_sensor_schema(
    icon="mdi:usb",
    entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
).extend(PORT_SCHEMA)


async def to_code(config):
    var = await text_sensor.new_text_sensor(config)
    hub = await cg.get_variable(config[CONF_UHUBCTL_ID])
    cg.add(hub.register_device_sensor(var, config[CONF_LOCATION], config[CONF_PORT]))
