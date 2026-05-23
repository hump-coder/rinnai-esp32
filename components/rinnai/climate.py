"""ESPHome climate platform for Rinnai water heaters.

Generates C++ that instantiates RinnaiClimate with the user-supplied pin config.
"""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import climate
from esphome.const import CONF_ID

DEPENDENCIES = ["esp32"]

rinnai_ns = cg.esphome_ns.namespace("rinnai")
RinnaiClimate = rinnai_ns.class_("RinnaiClimate", climate.Climate, cg.Component)

CONF_RX_PIN = "rx_pin"
CONF_TX_IN_PIN = "tx_in_pin"
CONF_TX_OUT_PIN = "tx_out_pin"
CONF_RX_INVERT = "rx_invert"
CONF_TX_IN_INVERT = "tx_in_invert"
CONF_TX_OUT_INVERT = "tx_out_invert"
CONF_TEMPERATURE_SYNC = "temperature_sync"

CONFIG_SCHEMA = (
    climate.CLIMATE_SCHEMA.extend(
        {
            cv.GenerateID(): cv.declare_id(RinnaiClimate),
            # RX pin: bus signal from heater + all remote control panels
            cv.Required(CONF_RX_PIN): cv.positive_int,
            # TX_IN pin: signal from local (wired) control panel MCU to heater
            cv.Required(CONF_TX_IN_PIN): cv.positive_int,
            # TX_OUT pin: optional proxy output, allows injecting override packets
            cv.Optional(CONF_TX_OUT_PIN, default=-1): cv.int_,
            # Invert RX signal (set true when using an inverting level-shifter)
            cv.Optional(CONF_RX_INVERT, default=False): cv.boolean,
            # Invert TX_IN signal
            cv.Optional(CONF_TX_IN_INVERT, default=False): cv.boolean,
            # Invert TX_OUT signal
            cv.Optional(CONF_TX_OUT_INVERT, default=False): cv.boolean,
            # Automatically nudge temperature to match the HA target via button overrides
            cv.Optional(CONF_TEMPERATURE_SYNC, default=True): cv.boolean,
        }
    ).extend(cv.COMPONENT_SCHEMA)
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await climate.register_climate(var, config)

    cg.add(var.set_rx_pin(config[CONF_RX_PIN]))
    cg.add(var.set_tx_in_pin(config[CONF_TX_IN_PIN]))
    cg.add(var.set_tx_out_pin(config[CONF_TX_OUT_PIN]))
    cg.add(var.set_rx_invert(config[CONF_RX_INVERT]))
    cg.add(var.set_tx_in_invert(config[CONF_TX_IN_INVERT]))
    cg.add(var.set_tx_out_invert(config[CONF_TX_OUT_INVERT]))
    cg.add(var.set_temperature_sync(config[CONF_TEMPERATURE_SYNC]))
