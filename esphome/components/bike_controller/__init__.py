import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import sensor, text_sensor
from esphome.const import CONF_ID, STATE_CLASS_MEASUREMENT, UNIT_PERCENT

AUTO_LOAD = ["sensor", "text_sensor"]
ns = cg.esphome_ns.namespace("bike_controller")
BikeController = ns.class_("BikeController", cg.PollingComponent)
Settings = ns.struct("Settings")

# Commissioning defaults; see controller.h. Positions are % of calibrated travel.
FLOAT_SETTINGS = {
    "min_position": 0.0, "max_position": 100.0, "gear_low": 0.0, "gear_high": 75.0, "sim_gain": 4.0,
    "erg_learn": 0.15, "erg_settle": 4.0, "erg_deadband": 0.04,
    "erg_rate": 30.0, "erg_min_cadence": 30.0, "erg_cadence_exponent": 1.25,
}


def validate_range(config):
    if config["min_position"] >= config["max_position"]:
        raise cv.Invalid("min_position must be below max_position")
    if config["min_position"] < 0 or config["max_position"] > 140:
        raise cv.Invalid("the range must lie within 0-140 % (the ERG model's reach)")
    return config


CONFIG_SCHEMA = cv.All(cv.Schema({
    cv.GenerateID(): cv.declare_id(BikeController),
    cv.Required("power_id"): cv.use_id(sensor.Sensor),
    cv.Required("cadence_id"): cv.use_id(sensor.Sensor),
    cv.Required("target_position"): sensor.sensor_schema(unit_of_measurement=UNIT_PERCENT, accuracy_decimals=1,
                                                         state_class=STATE_CLASS_MEASUREMENT),
    cv.Optional("gear"): sensor.sensor_schema(accuracy_decimals=0),
    cv.Optional("mode"): text_sensor.text_sensor_schema(),
    cv.Optional("event"): text_sensor.text_sensor_schema(),
    **{cv.Optional(key, default=value): cv.float_ for key, value in FLOAT_SETTINGS.items()},
    # Power at 80 rpm at every tenth of the travel, 0 to 100 %.
    cv.Optional("erg_model", default=[20, 27, 37, 50, 67, 90, 122, 164, 221, 298, 400]): cv.All(
        cv.ensure_list(cv.positive_float), cv.Length(min=11, max=11)),
    cv.Optional("start_gear", default=8): cv.int_range(min=1, max=24),
    cv.Optional("power_filter", default="1s"): cv.positive_time_period_milliseconds,
    cv.Optional("stale_timeout", default="3s"): cv.positive_time_period_milliseconds,
}).extend(cv.polling_component_schema("250ms")), validate_range)


async def to_code(config):
    # Designated initializers must follow the declaration order in Settings.
    values = {key: config[key] for key in FLOAT_SETTINGS}
    values["start_gear"] = config["start_gear"]
    values["erg_model"] = cg.ArrayInitializer(*config["erg_model"])
    values["power_filter_s"] = config["power_filter"].total_milliseconds / 1000.0
    values["stale_ms"] = config["stale_timeout"].total_milliseconds
    order = ("min_position", "max_position", "gear_low", "gear_high", "sim_gain", "start_gear",
             "erg_model", "erg_learn", "erg_settle", "erg_deadband", "erg_rate",
             "erg_min_cadence", "erg_cadence_exponent", "power_filter_s", "stale_ms")
    settings = cg.StructInitializer(Settings, *[(key, values[key]) for key in order])
    var = cg.new_Pvariable(config[CONF_ID], settings)
    await cg.register_component(var, config)
    cg.add(var.set_power_sensor(await cg.get_variable(config["power_id"])))
    cg.add(var.set_cadence_sensor(await cg.get_variable(config["cadence_id"])))
    cg.add(var.set_position_sensor(await sensor.new_sensor(config["target_position"])))
    if "gear" in config:
        cg.add(var.set_gear_sensor(await sensor.new_sensor(config["gear"])))
    if "mode" in config:
        cg.add(var.set_mode_sensor(await text_sensor.new_text_sensor(config["mode"])))
    if "event" in config:
        cg.add(var.set_event_sensor(await text_sensor.new_text_sensor(config["event"])))
