import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import ble_client, sensor
from esphome.const import CONF_ID, DEVICE_CLASS_POWER, STATE_CLASS_MEASUREMENT, UNIT_WATT

DEPENDENCIES = ["ble_client"]
AUTO_LOAD = ["sensor", "cycling_data"]
ns = cg.esphome_ns.namespace("ble_cycling")
BleCycling = ns.class_("BleCycling", cg.Component, ble_client.BLEClientNode)
CONFIG_SCHEMA = cv.Schema({
    cv.GenerateID(): cv.declare_id(BleCycling),
    cv.Required("power"): sensor.sensor_schema(unit_of_measurement=UNIT_WATT, accuracy_decimals=0,
        device_class=DEVICE_CLASS_POWER, state_class=STATE_CLASS_MEASUREMENT),
    cv.Required("cadence"): sensor.sensor_schema(unit_of_measurement="rpm", accuracy_decimals=0,
        state_class=STATE_CLASS_MEASUREMENT),
}).extend(ble_client.BLE_CLIENT_SCHEMA).extend(cv.COMPONENT_SCHEMA)

async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await ble_client.register_ble_node(var, config)
    cg.add(var.set_power_sensor(await sensor.new_sensor(config["power"])))
    cg.add(var.set_cadence_sensor(await sensor.new_sensor(config["cadence"])))
