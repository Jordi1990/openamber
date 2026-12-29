"""Reads an external energy meter (Shelly, HomeWizard) over the local network.

The meter to read is chosen at runtime (power_meter_package/power_meter_common.yaml): this component polls it over
HTTP every few seconds without blocking the main loop, and finds meters on the network with mDNS (ESP32 only;
the host simulator adds its mock meters itself).
"""

import esphome.codegen as cg
from esphome.components import socket
import esphome.config_validation as cv
from esphome.const import CONF_ID

DEPENDENCIES = ["network"]
AUTO_LOAD = ["socket", "json"]

power_meter_ns = cg.esphome_ns.namespace("power_meter")
PowerMeterClient = power_meter_ns.class_("PowerMeterClient", cg.Component)

CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(PowerMeterClient),
        }
    ).extend(cv.COMPONENT_SCHEMA),
    socket.consume_sockets(1, "power_meter"),
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    socket.require_ipv4_resolve()
