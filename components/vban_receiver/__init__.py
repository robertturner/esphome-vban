from esphome import pins
import esphome.codegen as cg

from esphome.components import socket

from esphome.components.esp32 import (
    add_idf_sdkconfig_option,
    get_esp32_variant,
    include_builtin_idf_component,
)

import esphome.config_validation as cv
from esphome.const import CONF_ID

CODEOWNERS = ["@robertturner"]
DEPENDENCIES = ["network", "esp32"]

AUTO_LOAD = ["socket"]

CONF_VBANRECEIVER_ID = "vban_receiver_id"
vban_receiver_ns = cg.esphome_ns.namespace("vban_receiver")
VBANReceiver = vban_receiver_ns.class_("VBANReceiver", cg.PollingComponent)

#CONF_SPEAKER = "speaker"
CONF_LISTEN_PORT = "listen_port"
CONF_STREAM_NAME = "stream_name"
CONF_SRC_IP = "src_ip"
CONF_IDLE_TIMEOUT_MS = "idle_timeout_ms"
CONF_TARGET_LATENCY_MS = "target_latency_ms"
CONF_SERVO_TIME_CONSTANT = "servo_time_constant"
CONF_MAX_CORRECTION_PPM = "max_correction_ppm"

# Shared with the target_latency number.
TARGET_LATENCY_MIN_MS = 40
TARGET_LATENCY_MAX_MS = 300

CONF_I2S_DOUT_PIN = "i2s_dout_pin"
CONF_I2S_MCLK_PIN = "i2s_mclk_pin"
CONF_I2S_BCLK_PIN = "i2s_bclk_pin"
CONF_I2S_LRCLK_PIN = "i2s_lrclk_pin"

def _consume_sockets(config):
    """Register socket needs for this component."""
    from esphome.components import socket
    socket.consume_sockets(1, "vban_receiver")(config)
    return config

CONFIG_SCHEMA = cv.All(
    cv.Schema({
        cv.GenerateID(): cv.declare_id(VBANReceiver),
        #cv.Required(CONF_SPEAKER): cv.use_id(speaker.Speaker),
        cv.Optional(CONF_LISTEN_PORT, default=6980): cv.port,
        cv.Optional(CONF_STREAM_NAME): cv.All(cv.string, cv.Length(max=16)),
        cv.Optional(CONF_SRC_IP): cv.string,
        cv.Optional(CONF_IDLE_TIMEOUT_MS, default=1500): cv.positive_int,
        # Total ring + DMA latency held by the output; the DMA queue alone is 12 ms.
        cv.Optional(CONF_TARGET_LATENCY_MS, default=60): cv.int_range(
            min=TARGET_LATENCY_MIN_MS, max=TARGET_LATENCY_MAX_MS
        ),
        # Rate servo: closed-loop time constant and correction limit.
        cv.Optional(CONF_SERVO_TIME_CONSTANT, default="30s"): cv.All(
            cv.positive_time_period_milliseconds,
            cv.Range(min=cv.TimePeriod(seconds=5), max=cv.TimePeriod(seconds=600)),
        ),
        cv.Optional(CONF_MAX_CORRECTION_PPM, default=200): cv.float_range(min=10, max=1000),
        cv.Required(CONF_I2S_DOUT_PIN): pins.internal_gpio_output_pin_number,
        cv.Optional(CONF_I2S_MCLK_PIN): pins.internal_gpio_output_pin_number,
        cv.Required(CONF_I2S_BCLK_PIN): pins.internal_gpio_output_pin_number,
        cv.Required(CONF_I2S_LRCLK_PIN): pins.internal_gpio_output_pin_number,
    }).extend(cv.polling_component_schema("10s")),
    _consume_sockets
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    
    include_builtin_idf_component("esp_driver_i2s")
    
    add_idf_sdkconfig_option("CONFIG_I2S_ISR_IRAM_SAFE", True)

    cg.add(var.set_listen_port(config[CONF_LISTEN_PORT]))
    if CONF_STREAM_NAME in config:
        cg.add(var.set_stream_name(config[CONF_STREAM_NAME]))
    if CONF_SRC_IP in config:
        cg.add(var.set_src_ip(config[CONF_SRC_IP]))
    cg.add(var.set_idle_timeout_ms(config[CONF_IDLE_TIMEOUT_MS]))
    cg.add(var.set_target_latency_ms(config[CONF_TARGET_LATENCY_MS]))
    cg.add(var.set_servo_time_constant(config[CONF_SERVO_TIME_CONSTANT].total_milliseconds / 1000.0))
    cg.add(var.set_max_correction_ppm(config[CONF_MAX_CORRECTION_PPM]))
    cg.add(var.set_dout_pin(config[CONF_I2S_DOUT_PIN]))
    if CONF_I2S_MCLK_PIN in config:
        cg.add(var.set_mclk_pin(config[CONF_I2S_MCLK_PIN]))
    cg.add(var.set_bclk_pin(config[CONF_I2S_BCLK_PIN]))
    cg.add(var.set_lrclk_pin(config[CONF_I2S_LRCLK_PIN]))
    
    
    
