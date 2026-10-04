import esphome.codegen as cg
import esphome.config_validation as cv
from esphome import automation
from esphome.components import sensor
from esphome.const import CONF_ID

DEPENDENCIES = ["ble_client", "sensor"]
ns = cg.esphome_ns.namespace("ble_cadence")
BleCadence = ns.class_("BleCadence", cg.Component)
CONFIG_SCHEMA = cv.Schema({
    cv.GenerateID(): cv.declare_id(BleCadence),
    cv.Required("source_id"): cv.use_id(sensor.Sensor),
    cv.Optional("timeout", default="5s"): cv.positive_time_period_milliseconds,
    cv.Required("on_cadence"): automation.validate_automation(single=True),
}).extend(cv.COMPONENT_SCHEMA)

async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    cg.add_define("USE_BLE_CADENCE")
    cg.add(var.set_source(await cg.get_variable(config["source_id"])))
    cg.add(var.set_timeout(config["timeout"]))
    await automation.build_automation(var.get_cadence_trigger(), [(cg.float_, "x")], config["on_cadence"])
