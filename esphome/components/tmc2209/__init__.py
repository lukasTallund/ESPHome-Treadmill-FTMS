import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import sensor, text_sensor, uart
from esphome.const import CONF_ID

DEPENDENCIES = ["uart"]
AUTO_LOAD = ["sensor", "text_sensor"]
ns = cg.esphome_ns.namespace("tmc2209")
TMC2209 = ns.class_("TMC2209", cg.PollingComponent, uart.UARTDevice)


def microsteps(value):
    value = cv.int_range(min=1, max=256)(value)
    if value & (value - 1):
        raise cv.Invalid("microsteps must be a power of two")
    return value


CONFIG_SCHEMA = cv.Schema({
    cv.GenerateID(): cv.declare_id(TMC2209),
    cv.Optional("address", default=0): cv.int_range(min=0, max=3),
    # Check the module: most carry 0.11 ohm sense resistors.
    cv.Optional("r_sense", default=0.11): cv.float_range(min=0.05, max=1.0),
    cv.Required("run_current"): cv.float_range(min=0.05, max=2.0),
    cv.Optional("hold_ratio", default=0.5): cv.percentage,
    cv.Optional("microsteps", default=16): microsteps,
    cv.Optional("reverse", default=False): cv.boolean,
    # StallGuard: DIAG fires when SG_RESULT < 2 * threshold, above min speed (steps/s).
    cv.Optional("stall_threshold", default=0): cv.int_range(min=0, max=255),
    cv.Optional("stall_min_speed", default=0): cv.positive_float,
    # Used when quiet mode is off: SpreadCycle above this speed (steps/s).
    cv.Optional("spreadcycle_speed", default=0): cv.positive_float,
    # Load-adaptive current; tune on the real mechanism before enabling.
    cv.Optional("coolstep", default=False): cv.boolean,
    cv.Optional("stall_guard_result"): sensor.sensor_schema(accuracy_decimals=0),
    cv.Optional("status"): text_sensor.text_sensor_schema(),
}).extend(cv.polling_component_schema("2s")).extend(uart.UART_DEVICE_SCHEMA)

FINAL_VALIDATE_SCHEMA = uart.final_validate_device_schema("tmc2209", require_tx=True, require_rx=True)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)
    cg.add_define("USE_TMC2209")
    for key in ("address", "r_sense", "run_current", "hold_ratio", "microsteps", "reverse", "stall_threshold",
                "stall_min_speed", "spreadcycle_speed", "coolstep"):
        cg.add(getattr(var, f"set_{key}")(config[key]))
    if "stall_guard_result" in config:
        cg.add(var.set_stall_result_sensor(await sensor.new_sensor(config["stall_guard_result"])))
    if "status" in config:
        cg.add(var.set_status_sensor(await text_sensor.new_text_sensor(config["status"])))
