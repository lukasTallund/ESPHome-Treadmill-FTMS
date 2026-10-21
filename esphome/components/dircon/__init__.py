import esphome.codegen as cg
import esphome.config_validation as cv
from esphome import automation
from esphome.components import esp32, esp32_ble_server, socket
from esphome.components.esp32_ble import bt_uuid
from esphome.const import CONF_ID, CONF_UUID

DEPENDENCIES = ["esp32", "wifi", "mdns"]
AUTO_LOAD = ["socket"]
MULTI_CONF = True
ns = cg.esphome_ns.namespace("dircon")
Dircon = ns.class_("Dircon", cg.Component)

# Only the treadmill profile bridges to BLE server characteristics; a bike
# build can run the cycling profile without any BLE server.
def validate_control(config):
    keys = ("on_target_power", "on_target_resistance", "on_simulation", "on_control_stop")
    if config["controllable"] and config["profile"] != "cycling_power":
        raise cv.Invalid("controllable requires the cycling_power profile")
    if "on_ride_gear" in config and config["profile"] != "zwift_ride":
        raise cv.Invalid("on_ride_gear requires the zwift_ride profile")
    if not config["controllable"] and any(k in config for k in keys):
        raise cv.Invalid("Control automations require controllable: true")
    return config

def validate_ble_server(config):
    if config["profile"] == "kickr_run" or config["characteristics"] or "grade_characteristic_id" in config:
        cv.requires_component("esp32_ble_server")(config)
    return config

CONFIG_SCHEMA = cv.All(cv.Schema({
    cv.GenerateID(): cv.declare_id(Dircon),
    cv.Optional("port", default=36866): cv.port,
    cv.Optional("name", default="KICKR RUN"): cv.All(cv.string_strict, cv.Length(min=1, max=63)),
    cv.Optional("profile", default="kickr_run"): cv.one_of("kickr_run", "cycling_power", "zwift_ride", lower=True),
    cv.Optional("grade_characteristic_id"): cv.use_id(esp32_ble_server.BLECharacteristic),
    cv.Optional("on_poll"): automation.validate_automation(single=True),
    # Cycling profile only: FTMS control for a resistance controller.
    cv.Optional("controllable", default=False): cv.boolean,
    cv.Optional("on_target_power"): automation.validate_automation(single=True),
    cv.Optional("on_target_resistance"): automation.validate_automation(single=True),
    cv.Optional("on_simulation"): automation.validate_automation(single=True),
    cv.Optional("on_control_stop"): automation.validate_automation(single=True),
    # zwift_ride profile only: Zwift's virtual gear ratio.
    cv.Optional("on_ride_gear"): automation.validate_automation(single=True),
    cv.Optional("characteristics", default=[]): cv.ensure_list(cv.Schema({
        cv.Required("characteristic_id"): cv.use_id(esp32_ble_server.BLECharacteristic),
        cv.Required("service_uuid"): bt_uuid,
        cv.Required(CONF_UUID): bt_uuid,
        cv.Required("properties"): cv.int_range(min=1, max=15),
    })),
}).extend(cv.COMPONENT_SCHEMA), validate_control, validate_ble_server, socket.consume_sockets(5, "dircon", socket.SocketType.TCP))

def full_uuid(value):
    return f"0000{value.lower()}-0000-1000-8000-00805f9b34fb" if len(value) == 4 else value.lower()

async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    cg.add(var.set_port(config["port"]))
    cg.add(var.set_name(config["name"]))
    cg.add(var.set_cycling_profile(config["profile"] == "cycling_power"))
    if config["profile"] == "zwift_ride":
        cg.add(var.set_ride_only(True))
    if config["profile"] in ("cycling_power", "zwift_ride"):
        esp32.add_idf_sdkconfig_option("CONFIG_MDNS_MULTIPLE_INSTANCE", True)
    if "grade_characteristic_id" in config:
        characteristic = await cg.get_variable(config["grade_characteristic_id"])
        cg.add(var.set_grade_characteristic(characteristic))
    for c in config["characteristics"]:
        characteristic = await cg.get_variable(c["characteristic_id"])
        cg.add(var.add_characteristic(full_uuid(c["service_uuid"]), full_uuid(c[CONF_UUID]), c["properties"], characteristic))
    if "on_poll" in config:
        await automation.build_automation(var.get_poll_trigger(), [], config["on_poll"])
    cg.add(var.set_controllable(config["controllable"]))
    if "on_ride_gear" in config:
        await automation.build_automation(var.get_ride_gear_trigger(), [(cg.float_, "ratio")], config["on_ride_gear"])
    if "on_target_power" in config:
        await automation.build_automation(var.get_target_power_trigger(), [(cg.float_, "watts")], config["on_target_power"])
    if "on_target_resistance" in config:
        await automation.build_automation(var.get_target_resistance_trigger(), [(cg.float_, "level")],
                                          config["on_target_resistance"])
    if "on_simulation" in config:
        await automation.build_automation(var.get_simulation_trigger(),
            [(cg.float_, "grade"), (cg.float_, "wind_speed"), (cg.float_, "crr"), (cg.float_, "cw")],
            config["on_simulation"])
    if "on_control_stop" in config:
        await automation.build_automation(var.get_control_stop_trigger(), [], config["on_control_stop"])
