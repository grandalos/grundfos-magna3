import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import number
import esphome.final_validate as fv
from esphome.const import CONF_ID, CONF_UNIT_OF_MEASUREMENT
from esphome.core import CORE
from . import ns, Magna3, CONF_PUMP_MODEL, PUMP_MODELS, SETPOINT_MODES

SetpointNumber = ns.class_("SetpointNumber", number.Number)
# unit, step; the range comes from the hub's pump_model (PUMP_MODELS in __init__.py)
MODES = {
    "constant_pressure": ("m", 0.01),
    "proportional_pressure": ("m", 0.01),
    "constant_curve": ("%", 1),
    "constant_temperature": ("°C", 1),
    "constant_flow": ("m³/h", 0.1),
    "differential_temperature": ("°C", 1),
}

def validate_unit(config):
    unit = MODES[config["control_mode"]][0]
    if CONF_UNIT_OF_MEASUREMENT in config and config[CONF_UNIT_OF_MEASUREMENT] != unit:
        raise cv.Invalid(f"This setpoint requires unit {unit}")
    config[CONF_UNIT_OF_MEASUREMENT] = unit
    return config

CONFIG_SCHEMA = cv.All(number.number_schema(SetpointNumber, icon="mdi:tune").extend({
    cv.Required("grundfos_magna3_id"): cv.use_id(Magna3),
    cv.Required("control_mode"): cv.one_of(*MODES, lower=True),
}), validate_unit)

def model_range(config, full_config):
    """(min, max) of this setpoint for the pump_model of its hub."""
    hubs = full_config.get("grundfos_magna3") or []
    if isinstance(hubs, dict):
        hubs = [hubs]
    hub_id = config["grundfos_magna3_id"].id
    found = [hub for hub in hubs if hub[CONF_ID].id == hub_id]
    if len(found) != 1:
        raise cv.Invalid(f"grundfos_magna3 hub {hub_id}: {len(found)} found, expected 1")
    model, mode = found[0][CONF_PUMP_MODEL], config["control_mode"]
    if mode not in PUMP_MODELS[model]:
        raise cv.Invalid(f"The {model} has no {mode} setpoint range in PUMP_MODELS (not measured yet, or the "
                         "pump does not offer the mode); add it in __init__.py", path=["control_mode"])
    return PUMP_MODELS[model][mode]

def final_validate(config):
    model_range(config, fv.full_config.get())
    return config

FINAL_VALIDATE_SCHEMA = final_validate

async def to_code(config):
    raw = SETPOINT_MODES[config["control_mode"]]
    unit, step = MODES[config["control_mode"]]
    minimum, maximum = model_range(config, CORE.config)
    var = cg.new_Pvariable(config[CONF_ID])
    await number.register_number(var, config, min_value=minimum, max_value=maximum, step=step)
    parent = await cg.get_variable(config["grundfos_magna3_id"])
    cg.add(var.set_parent(parent))
    cg.add(var.set_control_mode(raw))
    cg.add(parent.set_number(raw, var))
