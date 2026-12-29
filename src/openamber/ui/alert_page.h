#pragma once

// Service pages with the active errors and warnings: a coloured bar with the number of alerts and a card per alert.
// The texts are in script_ui_bindings.yaml. Cards only exist for active alerts, and are only built again when the
// set of alerts or the display language changes.

#include <cstdio>
#include <cstring>
#include "home_page.h"

namespace openamber_alerts {

using openamber_home::set_bg_color;
using openamber_home::set_text;
using openamber_home::set_text_color;
using openamber_home::set_visible;

static constexpr uint32_t COLOR_ERROR = 0xDC2626;
static constexpr uint32_t COLOR_ERROR_LIGHT = 0xFEE2E2;
static constexpr uint32_t COLOR_WARNING = 0xB45309;
static constexpr uint32_t COLOR_WARNING_LIGHT = 0xFEF3C7;

struct AlertItem {
  const char *title;        // "TO08 - Name", or only the name; must stay valid (oa_tr)
  const char *explanation;  // must stay valid (oa_tr)
  bool active;
};

class AlertList {
 public:
  AlertList(uint32_t color, uint32_t color_light) : color_(color), color_light_(color_light) {}

  /// one / many: heading of the bar for one alert and for several ("%d ...").
  void show(const AlertItem *items, int total, const char *one, const char *many, lv_obj_t *bar, lv_obj_t *bar_label,
            lv_obj_t *empty, lv_obj_t *list) {
    // The title pointers differ per alert and per language, so together they identify what is on the screen.
    uint32_t shown = 2166136261u;
    int count = 0;
    for (int i = 0; i < total; i++) {
      if (!items[i].active)
        continue;
      count++;
      shown = (shown ^ static_cast<uint32_t>(reinterpret_cast<uintptr_t>(items[i].title))) * 16777619u;
    }
    if (shown == this->shown_)
      return;
    this->shown_ = shown;

    set_visible(bar, count > 0);
    set_visible(empty, count == 0);
    set_visible(list, count > 0);
    if (count > 0) {
      char buf[64];
      snprintf(buf, sizeof(buf), count == 1 ? one : many, count);
      set_text(bar_label, buf);
    }
    lv_obj_clean(list);
    lv_obj_set_flex_flow(list, LV_FLEX_FLOW_COLUMN);
    for (int i = 0; i < total; i++) {
      if (items[i].active)
        this->add_card_(list, items[i]);
    }
  }

 private:
  void add_card_(lv_obj_t *list, const AlertItem &item) const {
    // "TO08 - Name": the code gets its own badge. Alerts without a code get an icon there.
    const char *name = item.title;
    char code[8] = "\U000F0026";
    const char *separator = strstr(item.title, " - ");
    const bool has_code = separator != nullptr && separator - item.title <= 4;
    if (has_code) {
      snprintf(code, sizeof(code), "%.*s", static_cast<int>(separator - item.title), item.title);
      name = separator + 3;
    }

    lv_obj_t *card = add_box_(list, LV_FLEX_FLOW_ROW);
    lv_obj_add_style(card, &id(setting_row_style), LV_PART_MAIN);
    lv_obj_set_style_pad_ver(card, 14, LV_PART_MAIN);
    lv_obj_set_style_pad_column(card, 18, LV_PART_MAIN);

    lv_obj_t *badge = lv_label_create(card);
    lv_obj_add_style(badge, &id(alert_badge_style), LV_PART_MAIN);
    lv_obj_set_style_bg_color(badge, lv_color_hex(this->color_light_), LV_PART_MAIN);
    lv_obj_set_style_text_color(badge, lv_color_hex(this->color_), LV_PART_MAIN);
    lv_label_set_text(badge, code);

    lv_obj_t *texts = add_box_(card, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_grow(texts, 1);
    lv_obj_set_height(texts, LV_SIZE_CONTENT);
    lv_obj_set_style_pad_top(texts, 5, LV_PART_MAIN);
    lv_obj_set_style_pad_row(texts, 6, LV_PART_MAIN);
    add_text_(texts, name, &id(alert_title_style));
    // Some explanations only repeat the name.
    const size_t length = strlen(name);
    if (strncmp(item.explanation, name, length) != 0 || strcmp(item.explanation + length, ".") != 0)
      add_text_(texts, item.explanation, &id(alert_text_style));
  }

  static lv_obj_t *add_box_(lv_obj_t *parent, lv_flex_flow_t flow) {
    lv_obj_t *box = lv_obj_create(parent);
    lv_obj_remove_style_all(box);
    lv_obj_remove_flag(box, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_remove_flag(box, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_flex_flow(box, flow);
    return box;
  }

  static void add_text_(lv_obj_t *parent, const char *text, const lv_style_t *style) {
    lv_obj_t *label = lv_label_create(parent);
    lv_obj_add_style(label, style, LV_PART_MAIN);
    lv_label_set_long_mode(label, LV_LABEL_LONG_WRAP);
    // Not copied to the heap: the texts are constants.
    lv_label_set_text_static(label, text);
  }

  uint32_t color_;
  uint32_t color_light_;
  uint32_t shown_{0};
};

inline AlertList &errors() {
  static AlertList list(COLOR_ERROR, COLOR_ERROR_LIGHT);
  return list;
}

inline AlertList &warnings() {
  static AlertList list(COLOR_WARNING, COLOR_WARNING_LIGHT);
  return list;
}

/// The tiles on the service page turn red or amber while there is something to read behind them.
inline void refresh_tiles() {
  const bool error = id(error_active).state;
  const bool warning = id(warning_active).state;
  set_bg_color(&id(service_tab_errors_icon), error ? COLOR_ERROR_LIGHT : 0xE6F1FB);
  set_text_color(&id(service_tab_errors_icon), error ? COLOR_ERROR : 0x185FA5);
  set_bg_color(&id(service_tab_warnings_icon), warning ? COLOR_WARNING_LIGHT : 0xE6F1FB);
  set_text_color(&id(service_tab_warnings_icon), warning ? COLOR_WARNING : 0x185FA5);
}

}  // namespace openamber_alerts
