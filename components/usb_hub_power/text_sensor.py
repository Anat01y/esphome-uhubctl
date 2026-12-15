import esphome.codegen as cg
from esphome.components import text_sensor
from esphome.const import CONF_PORT

from . import CONF_LOCATION, CONF_USB_HUB_POWER_ID, DEVICE_SENSOR_SCHEMA, PORT_SCHEMA

# What is on the port: "<vid:pid> <manufacturer> <product> <serial>", or off/empty/connected.
CONFIG_SCHEMA = DEVICE_SENSOR_SCHEMA.extend(PORT_SCHEMA)


async def to_code(config):
    var = await text_sensor.new_text_sensor(config)
    hub = await cg.get_variable(config[CONF_USB_HUB_POWER_ID])
    cg.add(
        hub.add_device_sensor(
            var, hub.get_port(config[CONF_LOCATION], config[CONF_PORT])
        )
    )
