import esphome.codegen as cg
import esphome.config_validation as cv
from esphome import automation
from esphome.components import uart
from esphome.const import CONF_ID

DEPENDENCIES = ["esp32", "uart"]
ns = cg.esphome_ns.namespace("xiao_ant")
XiaoAnt = ns.class_("XiaoAnt", cg.Component)
WILDCARD = -1


# Device IDs: 0 disables the role; the keyword selects any device ("any") or,
# for the footpod, an ID derived from the XIAO chip ("auto").
def device_id(keyword):
    def validator(value):
        if isinstance(value, str) and value.strip().lower() == keyword:
            return WILDCARD
        return cv.int_range(min=0, max=65535)(value)
    return validator


def distinct_footpod(config):
    footpod, cadence = config["footpod_device_id"], config["cadence_device_id"]
    if footpod > 0 and footpod == cadence:
        raise cv.Invalid("cadence_device_id must differ from the bridge's own footpod_device_id")
    return config


CONFIG_SCHEMA = cv.All(cv.Schema({
    cv.GenerateID(): cv.declare_id(XiaoAnt),
    # The XIAO firmware has no IDs of its own; they are sent over this UART.
    cv.Required("uart_id"): cv.use_id(uart.UARTComponent),
    cv.Optional("hr_device_id", default=0): device_id("any"),
    cv.Optional("cadence_device_id", default=0): device_id("any"),
    cv.Optional("power_device_id", default=0): device_id("any"),
    cv.Optional("footpod_device_id", default=0): device_id("auto"),
    cv.Optional("timeout", default="5s"): cv.positive_time_period_milliseconds,
    cv.Optional("on_heart_rate"): automation.validate_automation(single=True),
    cv.Optional("on_cadence"): automation.validate_automation(single=True),
    cv.Optional("on_power"): automation.validate_automation(single=True),
    cv.Optional("on_battery"): automation.validate_automation(single=True),
    cv.Optional("on_scan"): automation.validate_automation(single=True),
}).extend(cv.COMPONENT_SCHEMA), distinct_footpod)

async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    cg.add_define("USE_XIAO_ANT")
    cg.add(var.set_uart(await cg.get_variable(config["uart_id"])))
    for role, key in (("heart_rate", "hr"), ("cadence", "cadence"), ("power", "power"), ("footpod", "footpod")):
        if config[f"{key}_device_id"]:
            cg.add(getattr(var, f"enable_{role}")(max(config[f"{key}_device_id"], 0)))
    cg.add(var.set_timeout(config["timeout"]))
    for key in ("heart_rate", "cadence"):
        if f"on_{key}" in config:
            await automation.build_automation(getattr(var, f"get_{key}_trigger")(), [(cg.float_, "x")], config[f"on_{key}"])
    if "on_battery" in config:
        await automation.build_automation(var.get_battery_trigger(), [(cg.float_, "x")], config["on_battery"])
    if "on_scan" in config:
        await automation.build_automation(var.get_scan_trigger(),
            [(cg.int_, "device"), (cg.int_, "type"), (cg.int_, "rssi"), (cg.std_string, "page")], config["on_scan"])
    if "on_power" in config:
        await automation.build_automation(var.get_power_trigger(), [(cg.float_, "power"), (cg.float_, "cadence")],
                                          config["on_power"])
