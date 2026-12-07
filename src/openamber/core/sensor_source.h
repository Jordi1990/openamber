#pragma once

// Sources of the room temperature and of the outdoor humidity of the custom defrost
// (room_temperature_source_select and outdoor_humidity_source_select, core/selects.yaml).
// Core offers the first option (Tr / Geen) and "Extern": the numbers external_room_temperature and
// external_outdoor_humidity, filled from Home Assistant. Packages add their own options (the BLE
// package "BLE 1" to "BLE 3") and publish those values themselves.

static const char *const SENSOR_SOURCE_EXTERN = "Extern";

static bool sensor_source_is_extern(esphome::select::Select &select)
{
    return select.current_option() == SENSOR_SOURCE_EXTERN;
}

// The room temperature of the core options: the number with Extern, otherwise the wired Tr sensor.
static float sensor_source_room_temperature()
{
    if (sensor_source_is_extern(id(room_temperature_source_select)))
        return id(external_room_temperature).state;
    return id(room_temperature).state;
}

// Publishes the outdoor humidity of the core options: the number with Extern, NAN with Geen. Other
// options are published by their package.
static void sensor_source_update_outdoor_humidity()
{
    auto &select = id(outdoor_humidity_source_select);
    float value;
    if (sensor_source_is_extern(select))
        value = id(external_outdoor_humidity).state;
    else if (select.active_index().value_or(0) == 0)
        value = NAN;
    else
        return;
    float current = id(outdoor_humidity).state;
    if (std::isnan(value) ? !std::isnan(current) : value != current)
        id(outdoor_humidity).publish_state(value);
}
