#pragma once

// Glue between the power_meter component (power_meter.h) and its entities (power_meter_common.yaml): the
// stored meter and the power source. No display code, so builds without a display (Leejow) use the meter
// through Home Assistant; pairing is in power_meter_ui.h. All calls run in ESPHome's main loop.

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
#ifdef USE_POWER_METER_DISCOVERY
    const std::string &hostname = id(power_meter_hostname).state;
#else
    const std::string hostname;
#endif
    client.set_meter(power_meter_selected_type(), id(power_meter_host).state, hostname);
    client.set_channel(uint8_t(id(power_meter_channel_select).active_index().value_or(0)));
}

static bool power_meter_source_is_meter()
{
    return id(power_source_select).current_option() == "Energiemeter";
}

#ifdef USE_POWER_METER_DISCOVERY
// True while pairing or the client itself (new IP after a DHCP change) stores the address: the mDNS name and
// hostname stay, because they belong to the same meter.
static bool power_meter_keep_identity = false;
#endif

// Power from the chosen source (Energiemeter or Extern); NAN when it has no current value or the source is Geschat,
// then the estimate is used.
static float power_meter_source_power()
{
    if (power_meter_source_is_meter())
        return id(power_meter_client).power();
    if (id(power_source_select).current_option() == "Extern")
        return id(external_power_usage).state;
    return NAN;
}

// The chosen source is the meter but none is paired (any more): back to the estimate.
static void power_meter_check_source()
{
    if (power_meter_boot_ready && power_meter_source_is_meter() && !power_meter_paired())
        id(power_source_select).make_call().set_index(0).perform();
}

// A new address (power_meter_host). Entered by hand it can be another meter, so the mDNS name and hostname of the
// paired one are cleared; otherwise the lookup after failed requests would put the old meter's address back.
static void power_meter_address_changed()
{
    if (!power_meter_boot_ready)
        return;
#ifdef USE_POWER_METER_DISCOVERY
    if (!power_meter_keep_identity && id(power_meter_host).state != id(power_meter_client).host())
    {
        id(power_meter_name).make_call().set_value("").perform();
        id(power_meter_hostname).make_call().set_value("").perform();
    }
#endif
    power_meter_apply();
    power_meter_check_source();
}
