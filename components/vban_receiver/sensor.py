import esphome.codegen as cg
from esphome.components import sensor
import esphome.config_validation as cv
from esphome.const import (
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
    STATE_CLASS_TOTAL_INCREASING,
    UNIT_HERTZ,
    UNIT_MILLISECOND,
    UNIT_PARTS_PER_MILLION,
)

from . import (  # noqa: F401  pylint: disable=unused-import
    CONF_VBANRECEIVER_ID,
    VBANReceiver,
)


CONF_SAMPLERATE = "sample_rate"
CONF_BUFFER_FILL = "buffer_fill"
CONF_RATE_CORRECTION = "rate_correction"
CONF_UNDERRUNS = "underruns"
CONF_OVERRUNS = "overruns"
CONF_PACKETS_LOST = "packets_lost"

DEPENDENCIES = ["vban_receiver"]

CONFIG_SCHEMA = {
    cv.GenerateID(CONF_VBANRECEIVER_ID): cv.use_id(VBANReceiver),
    cv.Optional(CONF_SAMPLERATE): sensor.sensor_schema(
        unit_of_measurement=UNIT_HERTZ,
        icon="mdi:speedometer",
        accuracy_decimals=0,
        entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
    ),
    # Time-averaged ring + DMA latency; the servo holds it at target_latency_ms.
    cv.Optional(CONF_BUFFER_FILL): sensor.sensor_schema(
        unit_of_measurement=UNIT_MILLISECOND,
        icon="mdi:timer-sand",
        accuracy_decimals=2,
        state_class=STATE_CLASS_MEASUREMENT,
        entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
    ),
    # Output rate trim actually applied (positive = playing faster than nominal).
    cv.Optional(CONF_RATE_CORRECTION): sensor.sensor_schema(
        unit_of_measurement=UNIT_PARTS_PER_MILLION,
        icon="mdi:sine-wave",
        accuracy_decimals=1,
        state_class=STATE_CLASS_MEASUREMENT,
        entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
    ),
    cv.Optional(CONF_UNDERRUNS): sensor.sensor_schema(
        icon="mdi:arrow-collapse-down",
        accuracy_decimals=0,
        state_class=STATE_CLASS_TOTAL_INCREASING,
        entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
    ),
    cv.Optional(CONF_OVERRUNS): sensor.sensor_schema(
        icon="mdi:arrow-collapse-up",
        accuracy_decimals=0,
        state_class=STATE_CLASS_TOTAL_INCREASING,
        entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
    ),
    cv.Optional(CONF_PACKETS_LOST): sensor.sensor_schema(
        icon="mdi:package-variant-remove",
        accuracy_decimals=0,
        state_class=STATE_CLASS_TOTAL_INCREASING,
        entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
    ),
}

_SETTERS = {
    CONF_SAMPLERATE: "set_samplerate_sensor",
    CONF_BUFFER_FILL: "set_buffer_fill_sensor",
    CONF_RATE_CORRECTION: "set_rate_correction_sensor",
    CONF_UNDERRUNS: "set_underruns_sensor",
    CONF_OVERRUNS: "set_overruns_sensor",
    CONF_PACKETS_LOST: "set_packets_lost_sensor",
}


async def to_code(config):
    vban_receiver_component = await cg.get_variable(config[CONF_VBANRECEIVER_ID])

    for key, setter in _SETTERS.items():
        if sensor_conf := config.get(key):
            sens = await sensor.new_sensor(sensor_conf)
            cg.add(getattr(vban_receiver_component, setter)(sens))
