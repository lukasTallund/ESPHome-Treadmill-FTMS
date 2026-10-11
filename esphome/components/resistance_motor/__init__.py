from esphome import pins
import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import sensor, stepper, text_sensor
from esphome.const import CONF_ID, UNIT_PERCENT

AUTO_LOAD = ["sensor", "text_sensor"]
DEPENDENCIES = ["bike_controller"]
ns = cg.esphome_ns.namespace("resistance_motor")
ResistanceMotor = ns.class_("ResistanceMotor", cg.Component)
HomingSettings = ns.struct("HomingSettings")
bike_controller_ns = cg.esphome_ns.namespace("bike_controller")
tmc2209_ns = cg.esphome_ns.namespace("tmc2209")


def validate(config):
    if "stall_pin" not in config and "home_pin" not in config:
        raise cv.Invalid("Configure a stall_pin (TMC2209 DIAG) and/or a home_pin (stop switch)")
    if "stall_pin" in config and "driver_id" not in config:
        raise cv.Invalid("StallGuard homing needs driver_id to configure the TMC2209")
    if not 0 <= config["clearance_steps"] < config["travel_steps"]:
        raise cv.Invalid("clearance_steps must be between 0 and travel_steps")
    if config["max_seek_steps"] <= config["travel_steps"]:
        raise cv.Invalid("max_seek_steps must exceed travel_steps so homing can reach the stop from anywhere")
    return config


# Steps are what the STEP pin receives (microsteps). Positive = more resistance;
# invert the stepper's dir_pin if the motor turns the other way.
CONFIG_SCHEMA = cv.All(cv.Schema({
    cv.GenerateID(): cv.declare_id(ResistanceMotor),
    cv.Required("stepper_id"): cv.use_id(stepper.Stepper),
    cv.Required("controller_id"): cv.use_id(bike_controller_ns.class_("BikeController")),
    cv.Optional("driver_id"): cv.use_id(tmc2209_ns.class_("TMC2209")),
    cv.Optional("enable_pin"): pins.gpio_output_pin_schema,
    cv.Optional("stall_pin"): pins.internal_gpio_input_pin_schema,
    cv.Optional("home_pin"): pins.gpio_input_pin_schema,
    cv.Required("travel_steps"): cv.int_range(min=1),
    cv.Optional("clearance_steps", default=200): cv.int_range(min=0),
    cv.Optional("release_steps", default=400): cv.int_range(min=0),
    cv.Required("max_seek_steps"): cv.int_range(min=1),
    cv.Optional("stall_blanking", default="300ms"): cv.positive_time_period_milliseconds,
    cv.Optional("homing_timeout", default="60s"): cv.positive_time_period_milliseconds,
    cv.Optional("homing_speed", default=400): cv.positive_float,
    cv.Optional("homing_current"): cv.float_range(min=0.05, max=2.0),
    cv.Optional("speed", default=2000): cv.positive_float,
    cv.Optional("quiet_speed", default=800): cv.positive_float,
    cv.Optional("acceleration", default=4000): cv.positive_float,
    cv.Optional("quiet_acceleration", default=1500): cv.positive_float,
    cv.Optional("home_on_boot", default=False): cv.boolean,
    # For calibration in millimetres (jog position and travel).
    cv.Optional("steps_per_mm", default=400): cv.positive_float,
    cv.Optional("position"): sensor.sensor_schema(unit_of_measurement=UNIT_PERCENT, accuracy_decimals=0),
    cv.Optional("state"): text_sensor.text_sensor_schema(),
}).extend(cv.COMPONENT_SCHEMA), validate)


async def to_code(config):
    settings = cg.StructInitializer(
        HomingSettings,
        ("travel_steps", config["travel_steps"]),
        ("clearance_steps", config["clearance_steps"]),
        ("release_steps", config["release_steps"]),
        ("max_seek_steps", config["max_seek_steps"]),
        ("blanking_ms", config["stall_blanking"].total_milliseconds),
        ("timeout_ms", config["homing_timeout"].total_milliseconds),
    )
    var = cg.new_Pvariable(config[CONF_ID], settings)
    await cg.register_component(var, config)
    cg.add(var.set_stepper(await cg.get_variable(config["stepper_id"])))
    cg.add(var.set_controller(await cg.get_variable(config["controller_id"])))
    if "driver_id" in config:
        cg.add(var.set_driver(await cg.get_variable(config["driver_id"])))
    for key in ("enable_pin", "stall_pin", "home_pin"):
        if key in config:
            cg.add(getattr(var, f"set_{key}")(await cg.gpio_pin_expression(config[key])))
    cg.add(var.set_speeds(config["speed"], config["quiet_speed"], config["homing_speed"]))
    cg.add(var.set_accelerations(config["acceleration"], config["quiet_acceleration"]))
    if "homing_current" in config:
        cg.add(var.set_homing_current(config["homing_current"]))
    cg.add(var.set_home_on_boot(config["home_on_boot"]))
    cg.add(var.set_steps_per_mm(config["steps_per_mm"]))
    if "position" in config:
        cg.add(var.set_position_sensor(await sensor.new_sensor(config["position"])))
    if "state" in config:
        cg.add(var.set_state_sensor(await text_sensor.new_text_sensor(config["state"])))
