"""Minimal Grundfos MAGNA3 GENI/BLE setpoint component."""
import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import ble_client
from esphome.const import CONF_ID

DEPENDENCIES = ["ble_client"]
AUTO_LOAD = ["number", "sensor", "select", "switch", "text_sensor"]
MULTI_CONF = True
ns = cg.esphome_ns.namespace("grundfos_magna3")
Magna3 = ns.class_("Magna3", cg.PollingComponent, ble_client.BLEClientNode)
CONF_PUMP_MODEL = "pump_model"
# number.py control_mode -> RAW control mode
SETPOINT_MODES = {
    "constant_pressure": 0x00, "proportional_pressure": 0x01, "constant_curve": 0x02,
    "constant_temperature": 0x06, "constant_flow": 0x08, "differential_temperature": 0x0C,
}
# Setpoint ranges (min, max) per model, as each pump's own setpoint screen shows them. A mode missing from a
# model has not been measured on it: its number is a configuration error, never a borrowed scale.
PUMP_MODELS = {
    "MAGNA3 25-80": {
        "constant_pressure": (1.02, 7.45), "proportional_pressure": (1.94, 7.45), "constant_curve": (35, 100),
        "constant_temperature": (-10, 130), "constant_flow": (1.2, 10.5), "differential_temperature": (0, 140),
    },
    "MAGNA3 32-100": {
        "constant_pressure": (1.02, 9.49), "proportional_pressure": (1.94, 9.49), "constant_curve": (31, 100),
        "constant_temperature": (-10, 130), "constant_flow": (1.3, 11.6),
        "differential_temperature": (0, 140),
    },
}
DEFAULT_PUMP_MODEL = "MAGNA3 25-80"
CONFIG_SCHEMA = cv.Schema({
    cv.GenerateID(): cv.declare_id(Magna3),
    cv.Optional("request_encryption", default=False): cv.boolean,
    cv.Optional(CONF_PUMP_MODEL, default=DEFAULT_PUMP_MODEL): cv.one_of(*PUMP_MODELS, upper=True),
}).extend(
    ble_client.BLE_CLIENT_SCHEMA
).extend(cv.polling_component_schema("30s"))

async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    cg.add(var.set_request_encryption(config["request_encryption"]))
    for mode, (minimum, maximum) in PUMP_MODELS[config[CONF_PUMP_MODEL]].items():
        cg.add(var.set_setpoint_range(SETPOINT_MODES[mode], minimum, maximum))
    await cg.register_component(var, config)
    await ble_client.register_ble_node(var, config)
