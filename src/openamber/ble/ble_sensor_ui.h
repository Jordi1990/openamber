#pragma once

// Display text translation, defined in ui/i18n/oa_i18n_<lang>.h (ui_language).
static const char *oa_tr(const char *text);

// All calls run in ESPHome's main loop, like the esp32_ble_tracker
// advertisement callback.

// The paired slots are the options "BLE 1" to "BLE 3" of room_temperature_source_select and
// outdoor_humidity_source_select, between the first option and Extern (sensor_source_package_options).

// Slot of a "BLE n" option (-1: another option).
static int ble_sensor_option_slot(const char *option)
{
    if (strncmp(option, "BLE ", 4) != 0 || option[4] < '1' || option[4] >= char('1' + BLE_SENSOR_SLOTS) ||
        option[5] != '\0')
        return -1;
    return option[4] - '1';
}

// Slot chosen in a source select (-1: none), regardless of the switch.
static int ble_sensor_select_slot(esphome::select::Select &select)
{
    auto index = select.active_index();
    return index.has_value() ? ble_sensor_option_slot(select.option_at(*index)) : -1;
}

// Chooses slot `slot` in a source select; -1 moves a BLE choice to the first option (Tr / Geen).
static void ble_sensor_select_set_slot(esphome::select::Select &select, int slot)
{
    int current = ble_sensor_select_slot(select);
    if (current == slot)
        return;
    if (slot < 0)
    {
        select.make_call().set_index(0).perform();
        return;
    }
    char option[8];
    snprintf(option, sizeof(option), "BLE %d", slot + 1);
    select.make_call().set_option(option).perform();
}

static esphome::text::Text *ble_sensor_slot_text(unsigned slot)
{
    switch (slot)
    {
    case 0:
        return &id(ble_device_mac);
    case 1:
        return &id(ble_device_mac_2);
    default:
        return &id(ble_device_mac_3);
    }
}

// Slot chosen as room temperature source (-1: none), regardless of the switch.
static int ble_sensor_selected_source_slot()
{
    return ble_sensor_select_slot(id(room_temperature_source_select));
}

static bool ble_sensor_source_is_ble()
{
    return id(ble_enabled_switch).state && ble_sensor_selected_source_slot() >= 0;
}

static void ble_sensor_set_source(int slot)
{
    ble_sensor_select_set_slot(id(room_temperature_source_select), slot);
}

static void ble_sensor_update_source()
{
    bool enabled = id(ble_enabled_switch).state;
    int source = ble_sensor_selected_source_slot();
    // Bluetooth off or an unpaired slot: fall back to the wired sensor.
    if (ble_sensor_boot_ready && source >= 0 && (!enabled || ble_sensor_slot_text(source)->state.empty()))
    {
        ble_sensor_set_source(-1);
        source = -1;
    }
    const std::string *macs[BLE_SENSOR_SLOTS];
    for (unsigned i = 0; i < BLE_SENSOR_SLOTS; i++)
        macs[i] = &ble_sensor_slot_text(i)->state;
    uint64_t *models[BLE_SENSOR_SLOTS] = {&id(ble_device_model), &id(ble_device_model_2), &id(ble_device_model_3)};
    ble_sensor_update(enabled, source, macs, models);
}

// ── Outdoor humidity for the custom defrost ──
// Last fresh outdoor humidity and when it came in. Outdoor humidity changes slowly, so it is used for
// BLE_OUTDOOR_HUMIDITY_HOLD_MS after the sensor goes quiet (a cold battery or bad reception at night), instead of
// dropping the custom defrost back to its interval at the first timeout.
static float ble_outdoor_humidity_last = NAN;
static uint32_t ble_outdoor_humidity_last_ms = 0;
static int ble_outdoor_humidity_last_slot = -1;
static const uint32_t BLE_OUTDOOR_HUMIDITY_HOLD_MS = 6UL * 60 * 60 * 1000;

// Slot chosen as outdoor humidity source (-1: none), regardless of the switch.
static int ble_outdoor_humidity_selected_slot()
{
    return ble_sensor_select_slot(id(outdoor_humidity_source_select));
}

static void ble_outdoor_humidity_set_source(int slot)
{
    ble_sensor_select_set_slot(id(outdoor_humidity_source_select), slot);
}

// Publishes the humidity of the chosen slot into outdoor_humidity. Without a fresh reading the last one is kept for
// BLE_OUTDOOR_HUMIDITY_HOLD_MS, after that NAN (the custom defrost then works as without a sensor). Other sources
// are published by core (script update_outdoor_humidity_source).
static void ble_sensor_update_outdoor_humidity()
{
    if (!ble_sensor_boot_ready)
        return;
    int slot = ble_outdoor_humidity_selected_slot();
    // Bluetooth off or an unpaired slot: no source.
    if (slot >= 0 && (!id(ble_enabled_switch).state || ble_sensor_slot_text(slot)->state.empty()))
    {
        ble_outdoor_humidity_set_source(-1);
        slot = -1;
    }
    if (slot != ble_outdoor_humidity_last_slot)
    {
        ble_outdoor_humidity_last = NAN;
        ble_outdoor_humidity_last_slot = slot;
    }
    if (slot < 0)
        return;
    if (ble_sensor_slot_fresh(slot) && !std::isnan(ble_sensor_slots[slot].reading.humidity))
    {
        ble_outdoor_humidity_last = ble_sensor_slots[slot].reading.humidity;
        ble_outdoor_humidity_last_ms = ble_sensor_slots[slot].reading.received_ms;
    }
    if (!std::isnan(ble_outdoor_humidity_last) &&
        uint32_t(millis() - ble_outdoor_humidity_last_ms) >= BLE_OUTDOOR_HUMIDITY_HOLD_MS)
    {
        // Drop it once expired, so a millis() wrap cannot make it valid again.
        ble_outdoor_humidity_last = NAN;
    }
    float value = ble_outdoor_humidity_last;
    esphome::sensor::Sensor *target = &id(outdoor_humidity);
    float current = target->state;
    // Also publish a change between a valid (1-100 %) and an invalid reading, even within the 0.5 % tolerance.
    auto valid = [](float rh) { return !std::isnan(rh) && rh >= 1.0f && rh <= 100.0f; };
    if (std::isnan(value) != std::isnan(current) || valid(value) != valid(current) ||
        (!std::isnan(value) && fabsf(value - current) >= 0.5f))
        target->publish_state(value);
}

static bool ble_sensor_device_fresh(const BleSensorDevice &device)
{
    return device.model && device.reading.valid &&
           uint32_t(millis() - device.reading.received_ms) < BLE_SENSOR_READING_TIMEOUT_MS;
}

// Pair found sensor `index` into the first free slot.
static void ble_sensor_pair(unsigned index)
{
    if (!id(ble_enabled_switch).state || index >= BLE_SENSOR_DISCOVERY_LIMIT)
        return;
    BleSensorDevice devices[BLE_SENSOR_DISCOVERY_LIMIT];
    ble_sensor_discovery_snapshot(devices);
    if (!ble_sensor_device_fresh(devices[index]) || ble_sensor_slot_of(devices[index].address) >= 0)
        return;
    for (unsigned i = 0; i < BLE_SENSOR_SLOTS; i++)
    {
        if (!ble_sensor_slot_text(i)->state.empty())
            continue;
        char mac[18];
        ble_sensor_format_mac(devices[index].address, mac);
        ble_sensor_slot_text(i)->make_call().set_value(mac).perform();
        return;
    }
}

static void ble_sensor_unpair(unsigned slot)
{
    if (slot >= BLE_SENSOR_SLOTS)
        return;
    if (ble_sensor_selected_source_slot() == int(slot))
        ble_sensor_set_source(-1);
    if (ble_outdoor_humidity_selected_slot() == int(slot))
        ble_outdoor_humidity_set_source(-1);
    // Move the sensor to the found list with its model and last reading, so it can
    // be paired again right away instead of waiting for a scan response.
    const BleSensorSlot &s = ble_sensor_slots[slot];
    if (s.valid && ble_sensor_model_known(s.model))
        ble_sensor_remember_device(s.address, s.model, s.reading);
    ble_sensor_slot_text(slot)->make_call().set_value("").perform();
    uint64_t *models[BLE_SENSOR_SLOTS] = {&id(ble_device_model), &id(ble_device_model_2), &id(ble_device_model_3)};
    *models[slot] = 0;
}

// "21.3 °C   |   45% luchtvochtigheid"; BTHome sensors may lack humidity.
static void ble_sensor_format_reading(const BleSensorReading &reading, char *text, size_t size)
{
    if (std::isnan(reading.humidity))
        snprintf(text, size, "%.1f °C", reading.temperature);
    else
        snprintf(text, size, oa_tr("%.1f °C   |   %.0f%% luchtvochtigheid"), reading.temperature, reading.humidity);
}

static void ble_sensor_set_label(lv_obj_t *label, const char *text)
{
    if (strcmp(lv_label_get_text(label), text) != 0)
        lv_label_set_text(label, text);
}

static void ble_sensor_set_hidden(lv_obj_t *obj, bool hidden)
{
    if (hidden != lv_obj_has_flag(obj, LV_OBJ_FLAG_HIDDEN))
    {
        if (hidden)
            lv_obj_add_flag(obj, LV_OBJ_FLAG_HIDDEN);
        else
            lv_obj_clear_flag(obj, LV_OBJ_FLAG_HIDDEN);
    }
}

// True while Settings -> Connectiviteit -> Bluetooth is the open menu page.
static bool ble_sensor_bluetooth_page_visible()
{
    return !lv_obj_has_flag(&id(page_settings), LV_OBJ_FLAG_HIDDEN) &&
           lv_menu_get_cur_main_page(&id(settings_menu)) == &id(panel_wifi_page_bluetooth);
}

// max_name > 0 shortens the name for narrow widgets (ble_sensor_format_short_title).
static void ble_sensor_slot_title(unsigned slot, char *text, size_t size, size_t max_name = 0)
{
    const BleSensorSlot &s = ble_sensor_slots[slot];
    BleSensorAddress address;
    const BleSensorAddress *shown = nullptr;
    uint8_t model = 0;
    if (s.valid)
    {
        shown = &s.address;
        model = s.model;
    }
    else if (ble_sensor_parse_mac(ble_sensor_slot_text(slot)->state, address))
        shown = &address;
    if (shown != nullptr && max_name > 0)
        ble_sensor_format_short_title(*shown, model, text, size, max_name);
    else if (shown != nullptr)
        ble_sensor_format_title(*shown, model, text, size);
    else
        snprintf(text, size, "%s", ble_sensor_slot_text(slot)->state.c_str());
}

// Names a "BLE n" option in the source dropdowns (sensor_source_label_hook, ui/sensor_source_ui.h). Only paired
// sensors with Bluetooth on can be chosen.
static bool ble_sensor_source_label(const char *option, char *label, size_t size)
{
    int slot = ble_sensor_option_slot(option);
    if (slot < 0 || !id(ble_enabled_switch).state || ble_sensor_slot_text(slot)->state.empty())
        return false;
    // The 360 px dropdown fits about 34 characters next to the chevron.
    ble_sensor_slot_title(slot, label, size, 24);
    return true;
}

// ── Settings → Connectiviteit → Bluetooth ──
static void ble_sensor_update_bluetooth_page()
{
    bool enabled = id(ble_enabled_switch).state;
    lv_obj_t *sw = &id(ble_enabled_switch_ui);
    if (enabled != lv_obj_has_state(sw, LV_STATE_CHECKED))
    {
        if (enabled)
            lv_obj_add_state(sw, LV_STATE_CHECKED);
        else
            lv_obj_clear_state(sw, LV_STATE_CHECKED);
    }
    char text[160];
    if (!enabled)
        snprintf(text, sizeof(text), "%s", oa_tr("Schakel Bluetooth in om sensoren te koppelen."));
    else if (ble_sensor_host_failed)
        snprintf(text, sizeof(text), "%s", oa_tr("Bluetooth kon niet starten. Herstart het display om het opnieuw te proberen."));
    else if (ble_sensor_restart_required)
        snprintf(text, sizeof(text), "%s", oa_tr("Bluetooth start na een herstart: te weinig vrij geheugen om nu te starten."));
    else
        text[0] = '\0';
    ble_sensor_set_label(&id(ble_hint_label), text);
    ble_sensor_set_hidden(&id(ble_hint_label), text[0] == '\0');
    ble_sensor_set_hidden(&id(ble_sensors_section), !enabled);
    if (!enabled)
        return;

    // Paired sensors: green check with a current reading, warning otherwise.
    lv_obj_t *rows[] = {&id(ble_paired_row_0), &id(ble_paired_row_1), &id(ble_paired_row_2)};
    lv_obj_t *icons[] = {&id(ble_paired_icon_0), &id(ble_paired_icon_1), &id(ble_paired_icon_2)};
    lv_obj_t *labels[] = {&id(ble_paired_label_0), &id(ble_paired_label_1), &id(ble_paired_label_2)};
    int source = ble_sensor_selected_source_slot();
    unsigned paired = 0;
    for (unsigned i = 0; i < BLE_SENSOR_SLOTS; i++)
    {
        bool used = !ble_sensor_slot_text(i)->state.empty();
        ble_sensor_set_hidden(rows[i], !used);
        if (!used)
            continue;
        paired++;
        char title[64];
        ble_sensor_slot_title(i, title, sizeof(title));
        int outdoor = ble_outdoor_humidity_selected_slot();
        const char *role = int(i) == source && int(i) == outdoor ? oa_tr("  |  ruimte + buiten")
                           : int(i) == source                  ? oa_tr("  |  ruimtetemperatuur")
                           : int(i) == outdoor                 ? oa_tr("  |  buitenvochtigheid")
                                                               : "";
        const BleSensorSlot &slot = ble_sensor_slots[i];
        const char *icon = "\U000F0028";
        uint32_t color = 0xD97706;
        if (ble_sensor_slot_fresh(i))
        {
            char values[64];
            ble_sensor_format_reading(slot.reading, values, sizeof(values));
            snprintf(text, sizeof(text), oa_tr("%s%s\n%s   |   %lus geleden"), title, role, values,
                     (unsigned long)(uint32_t(millis() - slot.reading.received_ms) / 1000));
            icon = "\U000F05E0";
            color = 0x16A34A;
        }
        else
        {
            snprintf(text, sizeof(text), "%s%s\n%s", title, role,
                     slot.reading.received_ms ? oa_tr("Geen actuele meting") : oa_tr("Wacht op eerste meting"));
        }
        ble_sensor_set_label(labels[i], text);
        ble_sensor_set_label(icons[i], icon);
        lv_obj_set_style_text_color(icons[i], lv_color_hex(color), LV_PART_MAIN);
    }
    snprintf(text, sizeof(text), paired ? oa_tr("Gekoppelde sensoren (%u/%u)") : oa_tr("Nog geen sensoren gekoppeld (0/%u)"),
             paired ? paired : unsigned(BLE_SENSOR_SLOTS), unsigned(BLE_SENSOR_SLOTS));
    ble_sensor_set_label(&id(ble_paired_title), text);

    // Found sensors that are not paired yet.
    lv_obj_t *found[] = {&id(ble_device_row_0), &id(ble_device_row_1), &id(ble_device_row_2),
                         &id(ble_device_row_3), &id(ble_device_row_4), &id(ble_device_row_5),
                         &id(ble_device_row_6), &id(ble_device_row_7)};
    lv_obj_t *found_labels[] = {&id(ble_device_label_0), &id(ble_device_label_1), &id(ble_device_label_2),
                                &id(ble_device_label_3), &id(ble_device_label_4), &id(ble_device_label_5),
                                &id(ble_device_label_6), &id(ble_device_label_7)};
    lv_obj_t *pair_buttons[] = {&id(ble_device_pair_0), &id(ble_device_pair_1), &id(ble_device_pair_2),
                                &id(ble_device_pair_3), &id(ble_device_pair_4), &id(ble_device_pair_5),
                                &id(ble_device_pair_6), &id(ble_device_pair_7)};
    bool full = paired >= BLE_SENSOR_SLOTS;
    BleSensorDevice devices[BLE_SENSOR_DISCOVERY_LIMIT];
    ble_sensor_discovery_snapshot(devices);
    unsigned count = 0;
    for (unsigned i = 0; i < BLE_SENSOR_DISCOVERY_LIMIT; i++)
    {
        bool show = ble_sensor_device_fresh(devices[i]) && ble_sensor_slot_of(devices[i].address) < 0;
        ble_sensor_set_hidden(found[i], !show);
        if (!show)
            continue;
        count++;
        char mac[18], title[64], values[64];
        ble_sensor_format_mac(devices[i].address, mac);
        ble_sensor_format_title(devices[i].address, devices[i].model, title, sizeof(title));
        ble_sensor_format_reading(devices[i].reading, values, sizeof(values));
        snprintf(text, sizeof(text), "%s  %s\n%s", title, mac, values);
        ble_sensor_set_label(found_labels[i], text);
        if (full != lv_obj_has_state(pair_buttons[i], LV_STATE_DISABLED))
        {
            if (full)
                lv_obj_add_state(pair_buttons[i], LV_STATE_DISABLED);
            else
                lv_obj_clear_state(pair_buttons[i], LV_STATE_DISABLED);
            lv_obj_set_style_opa(pair_buttons[i], full ? LV_OPA_40 : LV_OPA_COVER, LV_PART_MAIN);
        }
    }
    if (ble_sensor_is_discovering())
        snprintf(text, sizeof(text), oa_tr("Gevonden sensoren  |  zoeken: %us  |  %u gevonden"), ble_sensor_discovery_seconds(),
                 count);
    else
        snprintf(text, sizeof(text), oa_tr("Gevonden sensoren  |  %u gevonden%s"), count,
                 full ? oa_tr("  |  ontkoppel eerst een sensor") : "");
    ble_sensor_set_label(&id(ble_discovery_status_label), text);
}

static void ble_sensor_update_ui()
{
    if (!ble_sensor_boot_ready)
        return;
    // The paired sensors may have changed: rename them in the source dropdowns.
    sensor_source_update_ui();
    if (ble_sensor_bluetooth_page_visible())
        ble_sensor_update_bluetooth_page();
}

// Connectiviteit -> Bluetooth menu page was opened: start a search.
static void ble_sensor_bluetooth_page_opened()
{
    if (ble_sensor_boot_ready && id(ble_enabled_switch).state && !ble_sensor_is_discovering())
        ble_sensor_begin_discovery();
    ble_sensor_update_source();
    ble_sensor_update_ui();
}
