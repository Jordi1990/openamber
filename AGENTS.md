# Agent instructions for OpenAmber

OpenAmber is ESPHome firmware (YAML packages + C++ controllers) that replaces the WinCE
controller of the Itho Daalderop Amber heat pump. These rules apply to every change made by an
AI agent (Claude, Codex, Copilot, ...) and are a good checklist for human contributors too.

## Repository map

- `src/openamber-*.yaml`: build targets. `waveshare-display` (ESP32-S3 + 5" touch display),
  `waveshare-p4` (ESP32-P4 display), `leejow` (ESP32 without display and without PSRAM),
  `virtual-display` (host/SDL simulator used by the tests).
- `src/openamber/core/`: entities (numbers, selects, switches, sensors, scripts) shared by all builds.
- `src/openamber/controllers/`: C++ control logic (heat/cool, DHW, defrost, compressor, pump, routines).
- `src/openamber/modbus/`: registers of the inside and outside unit.
- `src/openamber/ui/`: LVGL display (pages, settings menu, bindings, i18n). Only in display builds.
- `src/openamber/mock/`: mocked hardware for the virtual display.
- `tests/`: pytest end-to-end tests against the virtual display (see `tests/README.md`).
- `tools/i18n.py`: display translations, `tools/memory_report.py`: static RAM report for PRs.
- Default branch is `dev`. PRs target `dev` and are squash-merged.

## Language

- Code, identifiers, code comments, commit messages, PR titles and PR descriptions are in **English**.
- The display UI is written in Dutch and translated through `src/openamber/ui/i18n/translations.yaml`
  (see Display UI below). Entity names (what Home Assistant shows) are Dutch, like the existing ones.
- Comments explain *why* the code does something. Never refer to specific field data, dates or
  conversations (for example "seen in the 27/28 Nov data"): a later reader cannot know what that means.
  Describe the behaviour or condition itself instead.

## Heap and memory: save RAM during development

Internal RAM is the scarcest resource. The display builds run LVGL, WiFi, BLE, the API and EEBUS on
one chip, and the Leejow build has no PSRAM at all. Heap that is used once is rarely given back, and
fragmentation (`heap_max` = largest free block) causes failed allocations long before `heap_free` hits 0.
Treat every byte of internal RAM as a cost that needs a reason.

- **Check the memory report.** Every PR build posts a "memory report" comment comparing static
  internal RAM (DRAM + IRAM) with the `dev` baseline. Every byte of static RAM is a byte the heap loses.
  Explain any growth of more than ~1 kB in the PR description, and look for a way to win it back.
- **No dynamic allocation in loops or periodic code.** No `std::string` concatenation, `std::to_string`,
  `str_sprintf` or growing `std::vector`/`std::map` in `update_interval` lambdas, `loop()` or
  controller ticks. Use fixed `char` buffers with `snprintf` and preallocate containers once.
- **Constant tables go to flash.** Use `static constexpr` / `const` arrays (rodata) instead of
  containers that are filled at boot. Do not keep long strings in `globals`.
- **Large buffers on display builds go to PSRAM** (`heap_caps_malloc(..., MALLOC_CAP_SPIRAM)`), never
  in internal RAM. Code that also runs on Leejow must fit without PSRAM.
- **LVGL widgets cost heap.** Every `obj`, `label` and local style property is allocated at boot and
  stays. Reuse the shared styles (`setting_row_style`, `setting_step_btn_style`, ...) instead of inline
  style properties, avoid wrapper objects that add nothing, and do not add new font sizes or glyph sets
  when `font_text_20`/`font_text_24` and the existing icon glyphs cover it.
- **Only touch LVGL when a value changed.** `lv_label_set_text` reallocates the text and triggers a
  layout pass (2-10 ms). Compare first, like `set_label_text_()` in `src/openamber/ui/graph_page.h`.
- **Entities cost RAM too.** Every entity is an object plus API/web server state. A helper that is only
  used internally gets `internal: true`; do not add entities that duplicate an existing one.
- **Logging:** no high-frequency `ESP_LOGI`/`ESP_LOGD` with long format strings; use `ESP_LOGV` for
  per-tick traces.
- When a change could affect heap, check `Heap vrij`, `Heap max` and `Heap frag.` (System page, and the
  matching diagnostic sensors in Home Assistant) before and after on a real device, and mention it in the PR.

## Display UI rules

The ESP32 redraws slowly and scrolling a page is sluggish, so the settings UI is designed to never scroll.

- **At most 4 settings per settings page.** A page is a `*_content.yaml` with at most four
  `setting_row_style` rows. Need a fifth? Split the page: add a tile/sub-page in the category
  (`page_settings_tab_<category>_<page>.yaml` + `_content.yaml`, include it in `page_settings.yaml`)
  instead of making the page scrollable. Pages stay `scrollable: false`.
- Follow the existing row layout: title (`font_text_24`), one-line description below it
  (`font_text_20`, grey), the control on the right (stepper buttons, dropdown or switch).
- All texts in YAML use translation substitutions (`text: "${t_...}"`); texts set from C++ use
  `oa_tr("Dutch text")`. Add new texts to `src/openamber/ui/i18n/translations.yaml` with nl, en and de,
  then run `python tools/i18n.py generate` and make sure `python tools/i18n.py check` passes.
  Keep translations short enough to fit the row on 1024x600 in all three languages.
- Values on the display are updated through `src/openamber/ui/bindings/` (entity `on_value` -> widget),
  so the display follows changes made from Home Assistant.

## Home Assistant: optional control for everything

The display is optional (Leejow has none) and so is Home Assistant: the heat pump must run without
either. Everything a user can set or start on the display must also be possible from Home Assistant.

- Every setting is an ESPHome entity (`number`, `select`, `switch`, `button`, `datetime`, ...) in
  `src/openamber/core/` that survives a reboot: `restore_value: true` for numbers and selects,
  `restore_mode: RESTORE_DEFAULT_OFF` or `RESTORE_DEFAULT_ON` for switches. The display widget
  only calls that entity (`number.increment`, `select.set`, `switch.toggle`, ...); never keep a setting
  only in a UI global or a C++ member.
- Actions (start a routine, boost, reset) are a `button` or `switch` entity, not only an `on_click` lambda.
- Do not rename existing entity names: that changes the Home Assistant entity id and breaks users'
  automations and dashboards. If a rename is really needed, call it out in the PR.
- External inputs follow the existing "Extern" source pattern (a source select + a number that
  Home Assistant fills) instead of requiring a Home Assistant sensor.
- Diagnostic values get `entity_category: diagnostic`; rarely used ones `disabled_by_default: true`.
- Settings that matter for analysing behaviour are also sent to analytics (`core/analytics_scripts.yaml`).

## Tests and builds

- Behaviour changes get a test in `tests/` (pytest against the virtual display). Run the relevant test
  files with `python run_tests.py tests/test_<name>.py`; update `tests/README.md` for a new test file.
- The full suite and firmware builds take long (more than 10 minutes). Run only the affected tests while
  developing; the maintainer runs the full suite before merging.
  CI (`build-pr.yml`) runs on PRs that are ready for review, not on drafts.
- New hardware signals that the simulator needs are mocked in `src/openamber/mock/`.

## Pull requests

- **Title** in English, imperative, describing the user-visible change
  (e.g. "Add DHW boost button with its own power and setpoint increase").
- **Label every PR** with exactly one change type, used for the release changelog
  (`.github/release.yml`):
  - `new-feature`: new functionality or a new setting/entity.
  - `enhancement`: improves existing behaviour, UI or performance (including heap savings).
  - `bug`: fixes wrong behaviour.
  - `maintenance`: tests, CI, refactoring, tooling, no user-visible change.
  - `dependency`: ESPHome or library updates.
  Add `breaking-change` as well when users must act (renamed entity, changed default, removed setting).
- **Always link the documentation PR.** Every PR links its counterpart in
  [Jordi1990/openamber-docs](https://github.com/Jordi1990/openamber-docs) in the description
  (`Docs: Jordi1990/openamber-docs#<n>`), and the docs PR links back. User-visible changes (new or
  changed settings, entities, display pages, behaviour) need a docs PR. If none is needed, write
  `Docs: not needed (<reason>)`. Use the PR template in `.github/pull_request_template.md`.
- The description says what changes for the user, how it was tested, and the memory report impact.
