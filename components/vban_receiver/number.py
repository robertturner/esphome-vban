import esphome.codegen as cg
from esphome.components import number
import esphome.config_validation as cv
from esphome.const import (
    CONF_RESTORE_VALUE,
    ENTITY_CATEGORY_CONFIG,
    UNIT_MILLISECOND,
)

from . import (
    CONF_VBANRECEIVER_ID,
    TARGET_LATENCY_MAX_MS,
    TARGET_LATENCY_MIN_MS,
    VBANReceiver,
    vban_receiver_ns,
)

DEPENDENCIES = ["vban_receiver"]

CONF_TARGET_LATENCY = "target_latency"

TargetLatencyNumber = vban_receiver_ns.class_(
    "TargetLatencyNumber", number.Number, cg.Component, cg.Parented.template(VBANReceiver)
)

CONFIG_SCHEMA = {
    cv.GenerateID(CONF_VBANRECEIVER_ID): cv.use_id(VBANReceiver),
    # Changing it while a stream plays rebuilds the output (a gap of about the
    # new target) and re-locks the servo.
    cv.Optional(CONF_TARGET_LATENCY): number.number_schema(
        TargetLatencyNumber,
        unit_of_measurement=UNIT_MILLISECOND,
        icon="mdi:timer-cog-outline",
        entity_category=ENTITY_CATEGORY_CONFIG,
    )
    .extend({cv.Optional(CONF_RESTORE_VALUE, default=True): cv.boolean})
    .extend(cv.COMPONENT_SCHEMA),
}


async def to_code(config):
    parent = await cg.get_variable(config[CONF_VBANRECEIVER_ID])
    if conf := config.get(CONF_TARGET_LATENCY):
        var = await number.new_number(
            conf,
            min_value=TARGET_LATENCY_MIN_MS,
            max_value=TARGET_LATENCY_MAX_MS,
            step=1,
        )
        await cg.register_component(var, conf)
        await cg.register_parented(var, parent)
        cg.add(var.set_restore_value(conf[CONF_RESTORE_VALUE]))
