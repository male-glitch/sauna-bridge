import esphome.codegen as cg
from esphome.components import climate
import esphome.config_validation as cv

from .. import UkuBridge, uku_ns

DEPENDENCIES = ["uku_bridge"]

CONF_UKU_BRIDGE_ID = "uku_bridge_id"

UkuClimate = uku_ns.class_("UkuClimate", climate.Climate, cg.Component)

CONFIG_SCHEMA = (
    climate.climate_schema(UkuClimate)
    .extend({cv.GenerateID(CONF_UKU_BRIDGE_ID): cv.use_id(UkuBridge)})
    .extend(cv.COMPONENT_SCHEMA)
)


async def to_code(config):
    var = await climate.new_climate(config)
    await cg.register_component(var, config)
    parent = await cg.get_variable(config[CONF_UKU_BRIDGE_ID])
    cg.add(var.set_parent(parent))
