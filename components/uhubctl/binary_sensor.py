import esphome.codegen as cg
from esphome.components import binary_sensor
from esphome.const import CONF_PORT, DEVICE_CLASS_PLUG

from . import CONF_LOCATION, CONF_UHUBCTL_ID, PORT_SCHEMA

# A device is connected to the port (and the port is powered).
CONFIG_SCHEMA = binary_sensor.binary_sensor_schema(
    device_class=DEVICE_CLASS_PLUG,
).extend(PORT_SCHEMA)


async def to_code(config):
    var = await binary_sensor.new_binary_sensor(config)
    hub = await cg.get_variable(config[CONF_UHUBCTL_ID])
    cg.add(hub.register_connected_sensor(var, config[CONF_LOCATION], config[CONF_PORT]))
