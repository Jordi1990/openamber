#pragma once

// Display text translation, defined in ui/i18n/oa_i18n_<lang>.h (ui_language).
static const char *oa_tr(const char *text);

// All calls run in ESPHome's main loop, like the esp32_ble_tracker
// advertisement callback.

// room_temperature_source_select options; index 1..3 is paired slot 0..2, 4 "Extern" (the number
// external_room_temperature, set from Home Assistant).
static const char *const BLE_SENSOR_SOURCE_OPTIONS[1 + BLE_SENSOR_SLOTS] = {"Tr", "BLE 1", "BLE 2", "BLE 3"};
// Options of a source select in total: none/Tr, the BLE slots and Extern.
static const unsigned SENSOR_SOURCE_OPTION_COUNT = 1 + BLE_SENSOR_SLOTS + 1;
static const size_t SENSOR_SOURCE_EXTERN_INDEX = 1 + BLE_SENSOR_SLOTS;

// True when "Extern" is chosen in a source select.
static bool sensor_source_is_extern(esphome::select::Select &select)
{
    auto idx = select.active_index();
    return idx.has_value() && idx.value() == SENSOR_SOURCE_EXTERN_INDEX;
}

static void sensor_source_select_index(esphome::select::Select &select, size_t index)
{
    auto current = select.active_index();
    if (!current.has_value() || current.value() != index)
        select.make_call().set_index(index).perform();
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

// Slot chosen in the source select (-1: Tr), regardless of the switch.
static int ble_sensor_selected_source_slot()
{
    auto idx = id(room_temperature_source_select).active_index();
    if (!idx.has_value() || idx.value() < 1 || idx.value() > BLE_SENSOR_SLOTS)
        return -1;
    return int(idx.value()) - 1;
}

static bool ble_sensor_source_is_ble()
{
    return id(ble_enabled_switch).state && ble_sensor_selected_source_slot() >= 0;
}

static void ble_sensor_set_source(int slot)
{
    const char *option = BLE_SENSOR_SOURCE_OPTIONS[slot >= 0 && slot < int(BLE_SENSOR_SLOTS) ? slot + 1 : 0];
    if (id(room_temperature_source_select).current_option() != option)
        id(room_temperature_source_select).make_call().set_option(option).perform();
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
// outdoor_humidity_source_select options; index 1..3 is paired slot 0..2, 4 "Extern" (external_outdoor_humidity).
static const char *const BLE_OUTDOOR_HUMIDITY_OPTIONS[1 + BLE_SENSOR_SLOTS] = {"Geen", "BLE 1", "BLE 2", "BLE 3"};
static bool ble_outdoor_humidity_published = false;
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
    auto idx = id(outdoor_humidity_source_select).active_index();
    if (!idx.has_value() || idx.value() < 1 || idx.value() > BLE_SENSOR_SLOTS)
        return -1;
    return int(idx.value()) - 1;
}

static void ble_outdoor_humidity_set_source(int slot)
{
    const char *option = BLE_OUTDOOR_HUMIDITY_OPTIONS[slot >= 0 && slot < int(BLE_SENSOR_SLOTS) ? slot + 1 : 0];
    if (id(outdoor_humidity_source_select).current_option() != option)
        id(outdoor_humidity_source_select).make_call().set_option(option).perform();
}

// Publishes the humidity of the chosen BLE slot or of external_outdoor_humidity into outdoor_humidity. Without a
// fresh BLE reading the last one is kept for BLE_OUTDOOR_HUMIDITY_HOLD_MS, after that NAN (the custom defrost then
// works as without a sensor). Without a source outdoor_humidity stays NAN.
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
    bool external = sensor_source_is_extern(id(outdoor_humidity_source_select));
    esphome::sensor::Sensor *target = &id(outdoor_humidity);
    if (slot < 0 && !external)
    {
        ble_outdoor_humidity_last_slot = -1;
        // Clear the last BLE value once, so it does not linger without a source.
        if (ble_outdoor_humidity_published)
        {
            ble_outdoor_humidity_published = false;
            target->publish_state(NAN);
        }
        return;
    }
    float value;
    if (slot < 0)
    {
        ble_outdoor_humidity_last_slot = -1;
        value = id(external_outdoor_humidity).state;
    }
    else
    {
        if (slot != ble_outdoor_humidity_last_slot)
        {
            ble_outdoor_humidity_last = NAN;
            ble_outdoor_humidity_last_slot = slot;
        }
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
        value = ble_outdoor_humidity_last;
    }
    ble_outdoor_humidity_published = true;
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

// Adds "Extern" to a source dropdown. `indexes` maps dropdown entries to select indexes.
static void sensor_source_add_extern_option(esphome::select::Select &select, std::string &options, unsigned &count,
                                            unsigned &selected, int *indexes)
{
    options += "\n";
    options += oa_tr("Extern");
    if (sensor_source_is_extern(select))
        selected = count;
    indexes[count++] = int(SENSOR_SOURCE_EXTERN_INDEX);
}

// ── Room temperature source dropdown: "Tr (Bedraad)" plus paired sensors ──
// Select index (room_temperature_source_select) of each dropdown entry.
static int ble_sensor_dropdown_indexes[SENSOR_SOURCE_OPTION_COUNT] = {0};

static void ble_sensor_update_source_dropdown()
{
    std::string options = oa_tr("Tr (Bedraad)");
    unsigned count = 1, selected = 0;
    int source = ble_sensor_selected_source_slot();
    for (unsigned i = 0; i < BLE_SENSOR_SLOTS; i++)
    {
        if (!id(ble_enabled_switch).state || ble_sensor_slot_text(i)->state.empty())
            continue;
        char title[64];
        // The 360 px dropdown fits about 34 characters next to the chevron.
        ble_sensor_slot_title(i, title, sizeof(title), 24);
        options += "\n";
        options += title;
        if (int(i) == source)
            selected = count;
        ble_sensor_dropdown_indexes[count++] = int(1 + i);
    }
    sensor_source_add_extern_option(id(room_temperature_source_select), options, count, selected,
                                    ble_sensor_dropdown_indexes);
    lv_obj_t *dd = id(ble_source_dropdown).obj;
    if (options != lv_dropdown_get_options(dd))
        lv_dropdown_set_options(dd, options.c_str());
    if (lv_dropdown_get_selected(dd) != selected)
        lv_dropdown_set_selected(dd, selected);
}

static void ble_sensor_source_dropdown_changed()
{
    unsigned selected = lv_dropdown_get_selected(id(ble_source_dropdown).obj);
    sensor_source_select_index(id(room_temperature_source_select),
                               selected < SENSOR_SOURCE_OPTION_COUNT ? ble_sensor_dropdown_indexes[selected] : 0);
}

// ── Outdoor humidity source dropdown (custom defrost humidity page): "Geen" plus the paired sensors and Extern ──
// Select index (outdoor_humidity_source_select) of each dropdown entry.
static int ble_outdoor_humidity_dropdown_indexes[SENSOR_SOURCE_OPTION_COUNT] = {0};

static void ble_outdoor_humidity_update_dropdown()
{
    std::string options = oa_tr("Geen");
    unsigned count = 1, selected = 0;
    int source = ble_outdoor_humidity_selected_slot();
    for (unsigned i = 0; i < BLE_SENSOR_SLOTS; i++)
    {
        if (!id(ble_enabled_switch).state || ble_sensor_slot_text(i)->state.empty())
            continue;
        char title[64];
        ble_sensor_slot_title(i, title, sizeof(title), 24);
        options += "\n";
        options += title;
        if (int(i) == source)
            selected = count;
        ble_outdoor_humidity_dropdown_indexes[count++] = int(1 + i);
    }
    sensor_source_add_extern_option(id(outdoor_humidity_source_select), options, count, selected,
                                    ble_outdoor_humidity_dropdown_indexes);
    lv_obj_t *dd = id(set_custom_defrost_humidity_source_dd).obj;
    if (options != lv_dropdown_get_options(dd))
        lv_dropdown_set_options(dd, options.c_str());
    if (lv_dropdown_get_selected(dd) != selected)
        lv_dropdown_set_selected(dd, selected);

    // Extern is always offered, so there is always something to choose.
    int state = selected == 0 ? 1 : 2;
    if (state != id(custom_defrost_humidity_source_state))
    {
        id(custom_defrost_humidity_source_state) = state;
        id(update_custom_defrost_humidity_ui).execute();
    }
}

static void ble_outdoor_humidity_dropdown_changed()
{
    if (id(custom_defrost_humidity_source_state) == 0)
        return;
    unsigned selected = lv_dropdown_get_selected(id(set_custom_defrost_humidity_source_dd).obj);
    sensor_source_select_index(id(outdoor_humidity_source_select),
                               selected < SENSOR_SOURCE_OPTION_COUNT ? ble_outdoor_humidity_dropdown_indexes[selected] : 0);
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
    static bool placed = false;
    if (!placed)
    {
        lv_obj_move_to_index(&id(ble_source_row), 1);
        // The humidity source dropdown is part of the custom defrost page; the BLE package handles its changes.
        lv_obj_add_event_cb(id(set_custom_defrost_humidity_source_dd).obj,
                            [](lv_event_t *) { ble_outdoor_humidity_dropdown_changed(); }, LV_EVENT_VALUE_CHANGED, nullptr);
        placed = true;
    }
    ble_sensor_update_source_dropdown();
    ble_outdoor_humidity_update_dropdown();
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
