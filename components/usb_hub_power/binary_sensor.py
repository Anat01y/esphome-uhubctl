import esphome.codegen as cg
from esphome.components import binary_sensor
from esphome.const import CONF_PORT

from . import CONF_LOCATION, CONF_USB_HUB_POWER_ID, CONNECTED_SENSOR_SCHEMA, PORT_SCHEMA

# A device is connected to the port (and the port is powered).
CONFIG_SCHEMA = CONNECTED_SENSOR_SCHEMA.extend(PORT_SCHEMA)


async def to_code(config):
    var = await binary_sensor.new_binary_sensor(config)
    hub = await cg.get_variable(config[CONF_USB_HUB_POWER_ID])
    cg.add(
        hub.add_connected_sensor(
            var, hub.get_port(config[CONF_LOCATION], config[CONF_PORT])
        )
    )
