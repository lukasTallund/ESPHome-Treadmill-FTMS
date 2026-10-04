import esphome.codegen as cg
import esphome.config_validation as cv
from esphome import automation
from esphome.const import CONF_ID

DEPENDENCIES = ["esp32"]
ns = cg.esphome_ns.namespace("xiao_ant")
XiaoAnt = ns.class_("XiaoAnt", cg.Component)
CONFIG_SCHEMA = cv.Schema({
    cv.GenerateID(): cv.declare_id(XiaoAnt),
    cv.Required("hr_device_id"): cv.int_range(min=1, max=65535),
    cv.Optional("cadence_device_id", default=0): cv.int_range(min=0, max=65535),
    cv.Optional("timeout", default="5s"): cv.positive_time_period_milliseconds,
    cv.Required("on_heart_rate"): automation.validate_automation(single=True),
    cv.Required("on_cadence"): automation.validate_automation(single=True),
}).extend(cv.COMPONENT_SCHEMA)

async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    cg.add_define("USE_XIAO_ANT")
    cg.add(var.set_devices(config["hr_device_id"], config["cadence_device_id"]))
    cg.add(var.set_timeout(config["timeout"]))
    for key in ("heart_rate", "cadence"):
        await automation.build_automation(getattr(var, f"get_{key}_trigger")(), [(cg.float_, "x")], config[f"on_{key}"])
