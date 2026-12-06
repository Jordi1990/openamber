#pragma once

#include <cstdio>
#include <string>

// Simulator only (mock/ha_mock.yaml): the entity ID buffers of the device wizard's inputs, which the
// API owns on the device (api_wizard_input_<id>). Filled from the mock_ha_wizard_* text entities.
static char ha_mock_wizard_buffers[HA_SENSOR_ROLES][256] = {"", ""};

// As the wizard: an entity ID without a domain is ignored.
static void ha_mock_wizard_set(unsigned role, const std::string &entity_id)
{
    if (role >= HA_SENSOR_ROLES || (!entity_id.empty() && entity_id.find('.') == std::string::npos))
        return;
    snprintf(ha_mock_wizard_buffers[role], sizeof(ha_mock_wizard_buffers[role]), "%s", entity_id.c_str());
}
