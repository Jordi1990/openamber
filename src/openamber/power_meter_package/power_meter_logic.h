#pragma once

// Glue between the power_meter component (power_meter.h) and its entities (power_meter_common.yaml): the
// stored meter, the power source and pairing. No display code, so builds without a display (Leejow) use the
// meter through Home Assistant. All calls run in ESPHome's main loop.

using esphome::power_meter::FoundMeter;
using esphome::power_meter::MeterStatus;
using esphome::power_meter::MeterType;

static bool power_meter_boot_ready = false;

static MeterType power_meter_selected_type()
{
    size_t index = id(power_meter_type_select).active_index().value_or(0);
    return index <= size_t(MeterType::HOMEWIZARD) ? MeterType(index) : MeterType::NONE;
}

static bool power_meter_paired()
{
    return power_meter_selected_type() != MeterType::NONE && !id(power_meter_host).state.empty();
}

// Passes the stored meter and channel to the component.
static void power_meter_apply()
{
    auto &client = id(power_meter_client);
    client.set_meter(power_meter_selected_type(), id(power_meter_host).state, id(power_meter_hostname).state);
    client.set_channel(uint8_t(id(power_meter_channel_select).active_index().value_or(0)));
}

static bool power_meter_source_is_meter()
{
    return id(power_source_select).current_option() == "Energiemeter";
}

// "Shelly Gen2+" etc., for the labels.
static const char *power_meter_type_name(MeterType type)
{
    switch (type)
    {
    case MeterType::SHELLY_GEN1:
        return "Shelly Gen1";
    case MeterType::SHELLY_GEN2:
        return "Shelly Gen2+";
    case MeterType::HOMEWIZARD:
        return "HomeWizard";
    default:
        return "";
    }
}

// Name of the paired meter: the stored mDNS name, else its address.
static const char *power_meter_display_name()
{
    const std::string &name = id(power_meter_name).state;
    return name.empty() ? id(power_meter_host).state.c_str() : name.c_str();
}

// The chosen source is the meter but none is paired (any more): back to the estimate.
static void power_meter_check_source()
{
    if (power_meter_boot_ready && power_meter_source_is_meter() && !power_meter_paired())
        id(power_source_select).make_call().set_index(0).perform();
}

// Pair found meter `index`, replacing a meter paired before.
static void power_meter_pair(unsigned index)
{
    auto &client = id(power_meter_client);
    if (index >= client.found_count())
        return;
    const FoundMeter meter = client.found()[index];
    id(power_meter_name).make_call().set_value(meter.name).perform();
    id(power_meter_hostname).make_call().set_value(meter.hostname).perform();
    id(power_meter_host).make_call().set_value(meter.host).perform();
    id(power_meter_type_select).make_call().set_index(size_t(meter.type)).perform();
    id(power_meter_channel_select).make_call().set_index(0).perform();
    power_meter_apply();
}

static void power_meter_unpair()
{
    if (power_meter_source_is_meter())
        id(power_source_select).make_call().set_index(0).perform();
    id(power_meter_type_select).make_call().set_index(0).perform();
    id(power_meter_host).make_call().set_value("").perform();
    id(power_meter_name).make_call().set_value("").perform();
    id(power_meter_hostname).make_call().set_value("").perform();
    power_meter_apply();
}
