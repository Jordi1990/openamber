#pragma once

// Power of the backup element for the flow calibration (flow_calibration_power.yaml): the source for the routine
// (FlowCalibrationPowerSource) and the rows on Service -> Flowkalibratie. All calls run in ESPHome's main loop.

// Index in flow_cal_power_source_select.
enum class FlowCalPower : uint8_t
{
    MANUAL = 0,
    METER = 1,
    EXTERNAL = 2,
};

// Source, channel and meter of the running calibration: a change during the run would mix two measurements in one
// result.
static FlowCalPower flow_cal_run_source = FlowCalPower::MANUAL;
static uint8_t flow_cal_run_channel = 0;
static uint32_t flow_cal_run_meter = 0;
static SensorSourceDropdown flow_cal_power_dropdown;

// The meter is read every 5 s; an older value can still be from before the element switched.
static const uint32_t FLOW_CAL_METER_MAX_AGE_MS = 15000;
static const float FLOW_CAL_MANUAL_POWER_STEP_W = 50.0f;

static FlowCalPower flow_cal_power_selected()
{
    return FlowCalPower(id(flow_cal_power_source_select).active_index().value_or(0));
}

static uint8_t flow_cal_selected_channel()
{
    return uint8_t(id(flow_cal_meter_channel_select).active_index().value_or(0));
}

static float flow_cal_read_power(FlowCalPower source, uint8_t channel)
{
    if (source == FlowCalPower::EXTERNAL)
        return id(flow_cal_external_power).state;
    auto &client = id(power_meter_client);
    if (source != FlowCalPower::METER || client.reading_age_ms() > FLOW_CAL_METER_MAX_AGE_MS)
        return NAN;
    return client.channel_power(channel);
}

// FlowCalibrationPowerSource::manual, start and read (set at boot, flow_calibration_power.yaml).
static float flow_cal_entered_power()
{
    return id(flow_cal_manual_power).state;
}

static uint32_t flow_cal_meter_identity()
{
    return esphome::fnv1_hash(id(power_meter_client).host()) ^ uint32_t(id(power_meter_client).type());
}

static bool flow_cal_power_run_started()
{
    flow_cal_run_meter = flow_cal_meter_identity();
    flow_cal_run_source = flow_cal_power_selected();
    flow_cal_run_channel = flow_cal_selected_channel();
    return flow_cal_run_source != FlowCalPower::MANUAL;
}

static float flow_cal_run_power()
{
    if (flow_cal_run_source == FlowCalPower::METER && flow_cal_run_meter != flow_cal_meter_identity())
        return NAN;
    return flow_cal_read_power(flow_cal_run_source, flow_cal_run_channel);
}

static void flow_cal_power_source_dropdown_changed()
{
    sensor_source_dropdown_changed(id(flow_cal_power_source_select), id(flow_cal_power_source_dd).obj,
                                   flow_cal_power_dropdown);
}

static void flow_cal_channel_dropdown_changed()
{
    unsigned index = lv_dropdown_get_selected(id(flow_cal_channel_dd).obj);
    if (flow_cal_selected_channel() != index)
        id(flow_cal_meter_channel_select).make_call().set_index(index).perform();
}

static void flow_cal_manual_power_step(int direction)
{
    auto &number = id(flow_cal_manual_power);
    float value = number.state + direction * FLOW_CAL_MANUAL_POWER_STEP_W;
    value = std::max(number.traits.get_min_value(), std::min(number.traits.get_max_value(), value));
    number.make_call().set_value(value).perform();
}

static void flow_cal_power_update_ui()
{
    if (!power_meter_boot_ready)
        return;
    FlowCalPower source = flow_cal_power_selected();
    if (source == FlowCalPower::METER && !power_meter_paired())
    {
        // Calls this function again through on_value.
        id(flow_cal_power_source_select).make_call().set_index(size_t(FlowCalPower::MANUAL)).perform();
        return;
    }
    if (lv_obj_has_flag(&id(page_service), LV_OBJ_FLAG_HIDDEN) ||
        lv_menu_get_cur_main_page(&id(service_menu)) != &id(service_flow_calibration_page))
        return;
    sensor_source_fill_dropdown(id(flow_cal_power_source_select), id(flow_cal_power_source_dd).obj,
                                oa_tr("Handmatig"), flow_cal_power_dropdown, power_source_label_hook);
    power_meter_set_hidden(&id(flow_cal_manual_stepper), source != FlowCalPower::MANUAL);
    power_meter_set_hidden(id(flow_cal_channel_dd).obj, source != FlowCalPower::METER);
    power_meter_set_hidden(&id(flow_cal_external_value), source != FlowCalPower::EXTERNAL);

    char value[16];
    float power = source == FlowCalPower::MANUAL ? id(flow_cal_manual_power).state
                                                 : flow_cal_read_power(source, flow_cal_selected_channel());
    if (std::isnan(power))
        snprintf(value, sizeof(value), "- W");
    else
        snprintf(value, sizeof(value), "%.0f W", power);

    char info[96];
    const char *title = oa_tr("Vermogen element");
    switch (source)
    {
    case FlowCalPower::METER:
        title = oa_tr("Kanaal van het element");
        snprintf(info, sizeof(info), oa_tr("Nu gemeten: %s"), value);
        if (lv_dropdown_get_selected(id(flow_cal_channel_dd).obj) != flow_cal_selected_channel())
            lv_dropdown_set_selected(id(flow_cal_channel_dd).obj, flow_cal_selected_channel());
        break;
    case FlowCalPower::EXTERNAL:
        snprintf(info, sizeof(info), "%s", oa_tr("Waarde uit Home Assistant"));
        power_meter_set_label(&id(flow_cal_external_value), value);
        break;
    default:
        snprintf(info, sizeof(info), "%s", oa_tr("Standaard 2600 W"));
        power_meter_set_label(&id(flow_cal_manual_value), value);
        break;
    }
    power_meter_set_label(&id(flow_cal_power_title), title);
    power_meter_set_label(&id(flow_cal_power_info), info);
}
