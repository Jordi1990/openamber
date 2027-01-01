#pragma once

// The Energiemeter page (Settings -> Connectiviteit -> Energiemeter), the channel row on Algemeen ->
// Meetbronnen and the meter's name in the Vermogensbron dropdown, and pairing. Display builds only; the
// logic is in power_meter_logic.h. All calls run in ESPHome's main loop.

// Display text translation, defined in ui/i18n/oa_i18n.h (ui_language).
static const char *oa_tr(const char *text);

using esphome::power_meter::FoundMeter;
using esphome::power_meter::MeterStatus;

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

// Stores the address of the meter whose mDNS name and hostname are (or stay) stored.
static void power_meter_store_address(const std::string &host)
{
    power_meter_keep_identity = true;
    id(power_meter_host).make_call().set_value(host).perform();
    power_meter_keep_identity = false;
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
    power_meter_store_address(meter.host);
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

// Names the "Energiemeter" option in the Vermogensbron dropdown (power_source_label_hook,
// ui/sensor_source_ui.h). Only a paired meter can be chosen.
static bool power_meter_source_label(const char *option, char *label, size_t size)
{
    if (strcmp(option, "Energiemeter") != 0 || !power_meter_paired())
        return false;
    // The 360 px dropdown fits about 34 characters next to the chevron.
    char name[25];
    snprintf(name, sizeof(name), "%s", power_meter_display_name());
    snprintf(label, size, "%s", name);
    return true;
}

static void power_meter_set_label(lv_obj_t *label, const char *text)
{
    if (strcmp(lv_label_get_text(label), text) != 0)
        lv_label_set_text(label, text);
}

static void power_meter_set_hidden(lv_obj_t *obj, bool hidden)
{
    if (hidden != lv_obj_has_flag(obj, LV_OBJ_FLAG_HIDDEN))
    {
        if (hidden)
            lv_obj_add_flag(obj, LV_OBJ_FLAG_HIDDEN);
        else
            lv_obj_clear_flag(obj, LV_OBJ_FLAG_HIDDEN);
    }
}

// True while Settings -> Connectiviteit -> Energiemeter is the open menu page.
static bool power_meter_page_visible()
{
    return !lv_obj_has_flag(&id(page_settings), LV_OBJ_FLAG_HIDDEN) &&
           lv_menu_get_cur_main_page(&id(settings_menu)) == &id(panel_wifi_page_power_meter);
}

// "Shelly Gen2+  Pro3EM  |  192.168.1.50"
static void power_meter_format_details(MeterType type, const std::string &model, const std::string &host, char *text,
                                       size_t size)
{
    if (model.empty())
        snprintf(text, size, "%s  |  %s", power_meter_type_name(type), host.c_str());
    else
        snprintf(text, size, "%s  %s  |  %s", power_meter_type_name(type), model.c_str(), host.c_str());
}

// ── Settings → Connectiviteit → Energiemeter ──
static void power_meter_update_page()
{
    auto &client = id(power_meter_client);
    char text[200];

    // Paired meter: green check with a current reading, warning otherwise.
    bool paired = power_meter_paired();
    power_meter_set_hidden(&id(power_meter_paired_row), !paired);
    if (paired)
    {
        char details[96];
        power_meter_format_details(power_meter_selected_type(), "", id(power_meter_host).state, details,
                                   sizeof(details));
        const char *role = power_meter_source_is_meter() ? oa_tr("  |  vermogensbron") : "";
        const char *icon = "\U000F0028";
        uint32_t color = 0xD97706;
        switch (client.status())
        {
        case MeterStatus::OK:
            snprintf(text, sizeof(text), oa_tr("%s%s\n%s   |   %.0f W   |   %lus geleden"), power_meter_display_name(),
                     role, details, client.last_power(), (unsigned long)(client.reading_age_ms() / 1000));
            icon = "\U000F05E0";
            color = 0x16A34A;
            break;
        case MeterStatus::AUTH_REQUIRED:
            snprintf(text, sizeof(text), "%s%s\n%s", power_meter_display_name(), role,
                     oa_tr("Meter vraagt een wachtwoord: zet het wachtwoord uit"));
            break;
        case MeterStatus::BAD_RESPONSE:
            snprintf(text, sizeof(text), "%s%s\n%s", power_meter_display_name(), role,
                     oa_tr("Geen vermogen in het antwoord: controleer type en kanaal"));
            break;
        case MeterStatus::OFFLINE:
            snprintf(text, sizeof(text), "%s%s\n%s   |   %s", power_meter_display_name(), role, details,
                     oa_tr("Niet bereikbaar"));
            break;
        default:
            snprintf(text, sizeof(text), "%s%s\n%s   |   %s", power_meter_display_name(), role, details,
                     oa_tr("Wacht op eerste meting"));
            break;
        }
        power_meter_set_label(&id(power_meter_paired_label), text);
        power_meter_set_label(&id(power_meter_paired_icon), icon);
        lv_obj_set_style_text_color(&id(power_meter_paired_icon), lv_color_hex(color), LV_PART_MAIN);
    }
    power_meter_set_label(&id(power_meter_paired_title), paired ? oa_tr("Gekoppelde meter") : oa_tr("Nog geen meter gekoppeld"));

    // Found meters that are not the paired one. Three rows fit the page without scrolling, so a paired meter takes
    // the place of one.
    const unsigned max_rows = paired ? 2 : 3;
    lv_obj_t *rows[] = {&id(power_meter_found_row_0), &id(power_meter_found_row_1), &id(power_meter_found_row_2)};
    lv_obj_t *labels[] = {&id(power_meter_found_label_0), &id(power_meter_found_label_1),
                          &id(power_meter_found_label_2)};
    static_assert(sizeof(rows) / sizeof(rows[0]) == esphome::power_meter::DISCOVERY_LIMIT, "one row per found meter");
    unsigned count = 0;
    for (size_t i = 0; i < esphome::power_meter::DISCOVERY_LIMIT; i++)
    {
        bool show = i < client.found_count();
        const FoundMeter &meter = client.found()[i];
        if (count >= max_rows || (show && paired && meter.host == id(power_meter_host).state))
            show = false;
        power_meter_set_hidden(rows[i], !show);
        if (!show)
            continue;
        count++;
        char details[96];
        power_meter_format_details(meter.type, meter.model, meter.host, details, sizeof(details));
        snprintf(text, sizeof(text), "%s\n%s", meter.name.c_str(), details);
        power_meter_set_label(labels[i], text);
    }
    if (client.is_discovering())
        snprintf(text, sizeof(text), oa_tr("Gevonden meters  |  zoeken: %us  |  %u gevonden"), client.discovery_seconds(),
                 count);
    else
        snprintf(text, sizeof(text), oa_tr("Gevonden meters  |  %u gevonden"), count);
    power_meter_set_label(&id(power_meter_discovery_status_label), text);
}

// Channel row on Algemeen -> Meetbronnen: only while the meter is the power source, other sources have no channel.
static void power_meter_update_channel_row()
{
    bool in_use = power_meter_source_is_meter() && power_meter_paired();
    power_meter_set_hidden(&id(power_meter_channel_row), !in_use);
    unsigned channel = id(power_meter_channel_select).active_index().value_or(0);
    if (in_use && lv_dropdown_get_selected(id(power_meter_channel_dd).obj) != channel)
        lv_dropdown_set_selected(id(power_meter_channel_dd).obj, channel);
}

// Row "Stroomverbruik nu" on Algemeen -> Meetbronnen: the power in use now, so the effect of another source or
// channel shows right away (power_usage itself follows every 10 s).
static void power_meter_update_power_now()
{
    if (lv_obj_has_flag(&id(page_settings), LV_OBJ_FLAG_HIDDEN) ||
        lv_menu_get_cur_main_page(&id(settings_menu)) != &id(panel_general_page_meetbronnen))
        return;
    bool is_meter = power_meter_source_is_meter();
    bool is_external = id(power_source_select).current_option() == "Extern";
    float power = power_meter_source_power();
    // Right after a channel change the estimate would look like the value of that channel, so show none.
    bool waiting = is_meter && std::isnan(power) && id(power_meter_client).status() == MeterStatus::WAITING;
    const char *info;
    if (!is_meter && !is_external)
        info = oa_tr("Schatting van OpenAmber");
    else if (!std::isnan(power))
        info = is_meter ? oa_tr("Gemeten door de energiemeter") : oa_tr("Waarde uit Home Assistant");
    else
        info = waiting ? oa_tr("Wacht op eerste meting") : oa_tr("Geen actuele waarde van de bron: schatting");
    if (std::isnan(power) && !waiting)
        power = id(estimated_power_usage).state;
    char text[16];
    if (std::isnan(power))
        snprintf(text, sizeof(text), "- W");
    else
        snprintf(text, sizeof(text), "%.0f W", power);
    power_meter_set_label(&id(power_meter_now_value), text);
    power_meter_set_label(&id(power_meter_now_info), info);
}

static void power_meter_update_ui()
{
    if (!power_meter_boot_ready)
        return;
    power_meter_update_channel_row();
    power_meter_update_power_now();
    // The paired meter may have changed: rename it in the Vermogensbron dropdown.
    sensor_source_update_ui();
    if (power_meter_page_visible())
        power_meter_update_page();
}

// Connectiviteit -> Energiemeter menu page was opened: start a search.
static void power_meter_page_opened()
{
    if (power_meter_boot_ready && !id(power_meter_client).is_discovering())
        id(power_meter_client).begin_discovery();
    power_meter_update_ui();
}
