#pragma once

// Settings -> Connectiviteit -> Home Assistant: shows the sensors chosen in the device wizard of Home
// Assistant. Choosing them is only done in Home Assistant; the display only shows them. Uses the
// label helpers of ble/ble_sensor_ui.h.

// True while Settings -> Connectiviteit -> Home Assistant is the open menu page.
static bool ha_sensor_page_visible()
{
    return !lv_obj_has_flag(&id(page_settings), LV_OBJ_FLAG_HIDDEN) &&
           lv_menu_get_cur_main_page(&id(settings_menu)) == &id(panel_wifi_page_home_assistant);
}

static void ha_sensor_update_page()
{
    bool connected = ha_sensor_connected();
    ble_sensor_set_label(&id(ha_status_label), connected ? oa_tr("Verbonden") : oa_tr("Niet verbonden"));
    lv_obj_set_style_text_color(&id(ha_status_label), lv_color_hex(connected ? 0x16A34A : 0xD97706), LV_PART_MAIN);

    lv_obj_t *rows[HA_SENSOR_ROLES] = {&id(ha_linked_row_0), &id(ha_linked_row_1)};
    lv_obj_t *icons[HA_SENSOR_ROLES] = {&id(ha_linked_icon_0), &id(ha_linked_icon_1)};
    lv_obj_t *labels[HA_SENSOR_ROLES] = {&id(ha_linked_label_0), &id(ha_linked_label_1)};
    bool selected[HA_SENSOR_ROLES] = {ha_sensor_room_source_selected(), ha_sensor_outdoor_humidity_selected()};
    unsigned linked = 0;
    char text[200];
    for (unsigned i = 0; i < HA_SENSOR_ROLES; i++)
    {
        bool shown = ha_sensor_linked(i);
        ble_sensor_set_hidden(rows[i], !shown);
        if (!shown)
            continue;
        linked++;
        const HaSensorSlot &s = ha_sensor_slots[i];
        char title[96];
        ha_sensor_title(i, title, sizeof(title), 40);
        const char *role = i == HA_SENSOR_ROOM_TEMPERATURE ? oa_tr("  |  ruimtetemperatuur") : oa_tr("  |  buitenvochtigheid");
        char status[96];
        const char *icon = "\U000F0028";
        uint32_t color = 0xD97706;
        if (s.current)
        {
            if (i == HA_SENSOR_ROOM_TEMPERATURE)
                snprintf(status, sizeof(status), "%.1f %s", s.value, s.unit.empty() ? "°C" : s.unit.c_str());
            else
                snprintf(status, sizeof(status), "%.0f%%", s.value);
            icon = "\U000F05E0";
            color = 0x16A34A;
        }
        else if (!connected)
            snprintf(status, sizeof(status), "%s", oa_tr("Home Assistant niet verbonden"));
        else if (s.has_state)
            snprintf(status, sizeof(status), "%s", oa_tr("Geen waarde (niet beschikbaar)"));
        else
            snprintf(status, sizeof(status), "%s", oa_tr("Wacht op waarde van Home Assistant"));
        // Chosen in the wizard but not (yet) the source: say where to choose it.
        const char *hint = selected[i] ? "" : oa_tr("   |   geen bron");
        snprintf(text, sizeof(text), "%s%s\n%s   |   %s%s", title, role, s.entity_id.c_str(), status, hint);
        ble_sensor_set_label(labels[i], text);
        ble_sensor_set_label(icons[i], icon);
        lv_obj_set_style_text_color(icons[i], lv_color_hex(color), LV_PART_MAIN);
    }
    snprintf(text, sizeof(text), linked ? oa_tr("Gekoppelde sensoren (%u/%u)") : oa_tr("Nog geen sensoren gekoppeld (0/%u)"),
             linked ? linked : unsigned(HA_SENSOR_ROLES), unsigned(HA_SENSOR_ROLES));
    ble_sensor_set_label(&id(ha_linked_title), text);
}

static void ha_sensor_update_ui()
{
    if (ha_sensor_page_visible())
        ha_sensor_update_page();
}
