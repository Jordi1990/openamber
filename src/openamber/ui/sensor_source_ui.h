#pragma once

// Source dropdowns of the room temperature (Thermostaat -> Algemeen), of the outdoor humidity of the custom
// defrost (Defrost -> Algemeen) and of the power use (Algemeen -> Meetbronnen). They show the options of
// room_temperature_source_select, outdoor_humidity_source_select and power_source_select (core/selects.yaml):
// the first option, the options of other packages and Extern last. Other packages name their own options with
// sensor_source_label_hook (the BLE package: its paired sensors) or power_source_label_hook (the power meter
// package: its paired meter) and leave out the ones that cannot be chosen now.

static const char *oa_tr(const char *text);

// Writes the dropdown text of `option` into `label`; false leaves the option out.
using SensorSourceLabelHook = bool (*)(const char *option, char *label, size_t size);
static SensorSourceLabelHook sensor_source_label_hook = nullptr;
static SensorSourceLabelHook power_source_label_hook = nullptr;

// Refreshes the rows for the power of the element on Service -> Flowkalibratie (the power meter package).
static void (*flow_cal_power_update_hook)() = nullptr;

static const size_t SENSOR_SOURCE_MAX_OPTIONS = 8;

struct SensorSourceDropdown
{
    // Select index of each dropdown entry.
    int indexes[SENSOR_SOURCE_MAX_OPTIONS];
};
static SensorSourceDropdown sensor_source_room_dropdown;
static SensorSourceDropdown sensor_source_humidity_dropdown;
static SensorSourceDropdown sensor_source_power_dropdown;

static void sensor_source_fill_dropdown(esphome::select::Select &select, lv_obj_t *dd, const char *first,
                                        SensorSourceDropdown &dropdown,
                                        SensorSourceLabelHook hook = sensor_source_label_hook)
{
    if (dd == nullptr)
        return;
    // No heap: this also runs periodically.
    char options[SENSOR_SOURCE_MAX_OPTIONS * 65];
    size_t length = 0;
    options[0] = '\0';
    unsigned count = 0, selected = 0;
    size_t active = select.active_index().value_or(0);
    auto add = [&](size_t index, const char *label) {
        if (count >= SENSOR_SOURCE_MAX_OPTIONS)
            return;
        int written = snprintf(options + length, sizeof(options) - length, "%s%s", count > 0 ? "\n" : "", label);
        length = std::min(sizeof(options) - 1, length + size_t(std::max(written, 0)));
        if (index == active)
            selected = count;
        dropdown.indexes[count++] = int(index);
    };
    add(0, first);
    esphome::optional<size_t> external;
    for (size_t i = 1; i < select.size(); i++)
    {
        const char *option = select.option_at(i);
        if (strcmp(option, "Extern") == 0)
        {
            external = i;
            continue;
        }
        char label[64];
        if (hook != nullptr && hook(option, label, sizeof(label)))
            add(i, label);
    }
    if (external.has_value())
        add(*external, oa_tr("Extern"));
    if (strcmp(options, lv_dropdown_get_options(dd)) != 0)
        lv_dropdown_set_options(dd, options);
    if (lv_dropdown_get_selected(dd) != selected)
        lv_dropdown_set_selected(dd, selected);
}

static void sensor_source_dropdown_changed(esphome::select::Select &select, lv_obj_t *dd,
                                           const SensorSourceDropdown &dropdown)
{
    unsigned selected = lv_dropdown_get_selected(dd);
    size_t index = selected < SENSOR_SOURCE_MAX_OPTIONS ? size_t(dropdown.indexes[selected]) : 0;
    if (select.active_index().value_or(0) != index)
        select.make_call().set_index(index).perform();
}

static void sensor_source_update_ui()
{
    sensor_source_fill_dropdown(id(room_temperature_source_select), id(room_temperature_source_dd).obj,
                                oa_tr("Tr (Bedraad)"), sensor_source_room_dropdown);
    sensor_source_fill_dropdown(id(outdoor_humidity_source_select), id(set_custom_defrost_humidity_source_dd).obj,
                                oa_tr("Geen"), sensor_source_humidity_dropdown);
    sensor_source_fill_dropdown(id(power_source_select), id(set_power_source_dd).obj, oa_tr("Geschat"),
                                sensor_source_power_dropdown, power_source_label_hook);
}

static void sensor_source_room_dropdown_changed()
{
    sensor_source_dropdown_changed(id(room_temperature_source_select), id(room_temperature_source_dd).obj,
                                   sensor_source_room_dropdown);
}

static void sensor_source_humidity_dropdown_changed()
{
    sensor_source_dropdown_changed(id(outdoor_humidity_source_select), id(set_custom_defrost_humidity_source_dd).obj,
                                   sensor_source_humidity_dropdown);
}

static void sensor_source_power_dropdown_changed()
{
    sensor_source_dropdown_changed(id(power_source_select), id(set_power_source_dd).obj, sensor_source_power_dropdown);
}
