import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import sensor
from esphome.const import CONF_ID, DEVICE_CLASS_POWER, STATE_CLASS_MEASUREMENT, UNIT_WATT

AUTO_LOAD = ["sensor", "cycling_data"]
ns = cg.esphome_ns.namespace("ant_cycling")
AntCycling = ns.class_("AntCycling", cg.Component)
CONFIG_SCHEMA = cv.Schema({
    cv.GenerateID(): cv.declare_id(AntCycling),
    cv.Required("power"): sensor.sensor_schema(unit_of_measurement=UNIT_WATT, accuracy_decimals=0,
        device_class=DEVICE_CLASS_POWER, state_class=STATE_CLASS_MEASUREMENT),
    cv.Required("cadence"): sensor.sensor_schema(unit_of_measurement="rpm", accuracy_decimals=0,
        state_class=STATE_CLASS_MEASUREMENT),
}).extend(cv.COMPONENT_SCHEMA)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    cg.add(var.set_power_sensor(await sensor.new_sensor(config["power"])))
    cg.add(var.set_cadence_sensor(await sensor.new_sensor(config["cadence"])))
