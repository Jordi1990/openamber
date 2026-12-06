#pragma once

#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#ifdef USE_API_HOMEASSISTANT_STATES
#include "esphome/components/api/api_server.h"
#endif

// Home Assistant sensors as room temperature source and as outdoor humidity source of the custom
// defrost. The user picks them in Home Assistant, in the device wizard of OpenAmber (api: wizard in
// ha_sensor_api.yaml): an entity picker that only offers temperature or humidity sensors. Home
// Assistant sends the chosen entity IDs after every connection; the device does not store them.
// The display only shows them (Settings -> Connectiviteit -> Home Assistant).
// Each role has a homeassistant sensor that follows the chosen entity (its value arrives through
// ha_sensor_on_value) and the entity ID buffer of its wizard input (ha_sensor_attach); OpenAmber
// also follows the unit_of_measurement and friendly_name attributes of that entity. The host
// simulator has no API and fills both from mock/ha_mock.yaml.
// Everything here runs in ESPHome's main loop.

static const char *HA_SENSOR_TAG = "ha_sensor";

enum HaSensorRole : uint8_t
{
    HA_SENSOR_ROOM_TEMPERATURE = 0,
    HA_SENSOR_OUTDOOR_HUMIDITY = 1,
};
static const unsigned HA_SENSOR_ROLES = 2;
// Home Assistant only sends a state when it changes, so a value is not "old" because no update
// arrived. It stops being current once HA reports it unavailable or not numeric, or once the API
// connection is gone; the last value is used for this long after that, the same timeout as a BLE
// sensor, before the source counts as missing (H01).
static const uint32_t HA_SENSOR_READING_TIMEOUT_MS = 600000;

struct HaSensorSlot
{
    const char *buffer = nullptr; // entity ID buffer of the wizard input ("" until HA sent it)
    std::string entity_id;        // entity the values below belong to
    std::string name;             // friendly_name attribute ("" until HA sent it)
    std::string unit;             // unit_of_measurement attribute
    float value = NAN;            // last state, NAN when it was not numeric
    bool has_state = false;       // a state arrived for this entity
    bool current = false;         // numeric state and HA connected
    bool had_value = false;       // was current at least once since the entity was chosen
    uint32_t lost_ms = 0;         // when it stopped being current (valid while had_value && !current)
    uint32_t linked_ms = 0;       // when the entity was chosen (or boot), for the H01 grace time
};
static HaSensorSlot ha_sensor_slots[HA_SENSOR_ROLES];
static bool ha_sensor_boot_ready = false;
// The host simulator has no API: its mock (mock/ha_mock.yaml) sets this and the values.
static bool ha_sensor_mock_connected = false;

static bool ha_sensor_connected()
{
#ifdef USE_API_HOMEASSISTANT_STATES
    // A client with a state subscription is Home Assistant (a log viewer does not subscribe).
    return esphome::api::global_api_server != nullptr && esphome::api::global_api_server->is_connected(true);
#else
    return ha_sensor_mock_connected;
#endif
}

static bool ha_sensor_linked(unsigned role)
{
    return role < HA_SENSOR_ROLES && !ha_sensor_slots[role].entity_id.empty();
}

// Recompute `current` after a value or connection change; remembers when the value was lost.
static void ha_sensor_refresh(unsigned role)
{
    HaSensorSlot &s = ha_sensor_slots[role];
    bool current = !s.entity_id.empty() && s.has_state && !std::isnan(s.value) && ha_sensor_connected();
    if (current)
        s.had_value = true;
    else if (s.current)
        s.lost_ms = millis();
    s.current = current;
}

// Follows the wizard's choice: another entity starts from nothing.
static void ha_sensor_sync_entity(unsigned role)
{
    HaSensorSlot &s = ha_sensor_slots[role];
    const char *chosen = s.buffer != nullptr ? s.buffer : "";
    if (s.entity_id == chosen)
        return;
    ESP_LOGI(HA_SENSOR_TAG, "%s: %s", role == HA_SENSOR_ROOM_TEMPERATURE ? "Room temperature" : "Outdoor humidity",
             chosen[0] ? chosen : "(none)");
    const char *buffer = s.buffer;
    s = HaSensorSlot();
    s.buffer = buffer;
    s.entity_id = chosen;
    s.linked_ms = millis();
}

// ── Values from Home Assistant (the homeassistant sensors and API subscriptions, or the mock) ──
// NAN: unavailable, unknown or not numeric.
static void ha_sensor_on_value(unsigned role, float value)
{
    if (role >= HA_SENSOR_ROLES)
        return;
    ha_sensor_sync_entity(role);
    HaSensorSlot &s = ha_sensor_slots[role];
    if (s.entity_id.empty())
        return;
    s.value = std::isfinite(value) ? value : NAN;
    s.has_state = true;
    ha_sensor_refresh(role);
}

static void ha_sensor_on_unit(unsigned role, const char *unit)
{
    if (role >= HA_SENSOR_ROLES)
        return;
    ha_sensor_sync_entity(role);
    ha_sensor_slots[role].unit = unit;
}

static void ha_sensor_on_name(unsigned role, const char *name)
{
    if (role >= HA_SENSOR_ROLES)
        return;
    ha_sensor_sync_entity(role);
    ha_sensor_slots[role].name = name;
}

// Gives a role the entity ID buffer of its wizard input. On the device this also subscribes to the
// unit and name of the chosen entity: the subscriptions point at the buffer, so they follow the
// wizard's choice, and the API sends them to Home Assistant again when the choice is set.
static void ha_sensor_attach(unsigned role, const char *buffer)
{
    if (role >= HA_SENSOR_ROLES)
        return;
    ha_sensor_slots[role].buffer = buffer;
#ifdef USE_API_HOMEASSISTANT_STATES
    auto *api = esphome::api::global_api_server;
    if (api == nullptr)
        return;
    api->subscribe_home_assistant_state(buffer, "unit_of_measurement",
                                        std::function<void(esphome::StringRef)>([role](esphome::StringRef unit) {
                                            ha_sensor_on_unit(role, unit.c_str());
                                        }));
    api->subscribe_home_assistant_state(buffer, "friendly_name",
                                        std::function<void(esphome::StringRef)>([role](esphome::StringRef name) {
                                            ha_sensor_on_name(role, name.c_str());
                                        }));
#endif
}

// Every 2 s: follows the wizard's choice and connection changes.
static void ha_sensor_tick()
{
    for (unsigned i = 0; i < HA_SENSOR_ROLES; i++)
    {
        ha_sensor_sync_entity(i);
        ha_sensor_refresh(i);
    }
}

// Current value, or the last one within the timeout after it was lost.
static bool ha_sensor_fresh(unsigned role)
{
    if (role >= HA_SENSOR_ROLES)
        return false;
    const HaSensorSlot &s = ha_sensor_slots[role];
    if (s.current)
        return true;
    return s.had_value && uint32_t(millis() - s.lost_ms) < HA_SENSOR_READING_TIMEOUT_MS;
}

// Room temperature in °C (a sensor in °F is converted), NAN without a fresh value.
static float ha_sensor_room_temperature()
{
    if (!ha_sensor_fresh(HA_SENSOR_ROOM_TEMPERATURE))
        return NAN;
    const HaSensorSlot &s = ha_sensor_slots[HA_SENSOR_ROOM_TEMPERATURE];
    float celsius = s.unit == "°F" ? (s.value - 32.0f) * 5.0f / 9.0f : s.value;
    return celsius >= -40.0f && celsius <= 80.0f ? celsius : NAN;
}

// Outdoor relative humidity in %, NAN without a fresh value.
static float ha_sensor_outdoor_humidity()
{
    if (!ha_sensor_fresh(HA_SENSOR_OUTDOOR_HUMIDITY))
        return NAN;
    float rh = ha_sensor_slots[HA_SENSOR_OUTDOOR_HUMIDITY].value;
    return rh >= 0.0f && rh <= 100.0f ? rh : NAN;
}

// "HA: Woonkamer temperatuur": the friendly name, or the entity ID until HA sent it. max_name > 0
// cuts the name to that many characters with "..." for narrow widgets.
static void ha_sensor_title(unsigned role, char *text, size_t size, size_t max_name = 0)
{
    const HaSensorSlot &s = ha_sensor_slots[role];
    std::string name = !s.name.empty() ? s.name : s.entity_id;
    if (max_name > 3 && name.size() > max_name)
        name = name.substr(0, max_name - 3) + "...";
    snprintf(text, size, "HA: %s", name.c_str());
}

// ── Sources: room_temperature_source_select and outdoor_humidity_source_select ──
// Both selects have "Home Assistant" after the BLE slots (ble/ble_common.yaml). The choice stays when
// no entity is chosen (yet): after a reboot Home Assistant only sends it once it is connected.
static const size_t HA_SENSOR_SOURCE_INDEX = 4;

static bool ha_sensor_source_selected(esphome::select::Select &select)
{
    auto idx = select.active_index();
    return idx.has_value() && idx.value() == HA_SENSOR_SOURCE_INDEX;
}

static bool ha_sensor_room_source_selected()
{
    return ha_sensor_source_selected(id(room_temperature_source_select));
}

static bool ha_sensor_outdoor_humidity_selected()
{
    return ha_sensor_source_selected(id(outdoor_humidity_source_select));
}

// H01: Home Assistant is the room temperature source but gave no usable temperature for the timeout:
// after the value was lost, or since the entity was chosen (or since boot) when it never had one.
static bool ha_sensor_room_source_missing()
{
    if (!ha_sensor_boot_ready || !ha_sensor_room_source_selected() || !std::isnan(ha_sensor_room_temperature()))
        return false;
    const HaSensorSlot &s = ha_sensor_slots[HA_SENSOR_ROOM_TEMPERATURE];
    // Had a value: it is past the timeout, or out of range.
    if (s.had_value)
        return true;
    return uint32_t(millis() - s.linked_ms) >= HA_SENSOR_READING_TIMEOUT_MS;
}
