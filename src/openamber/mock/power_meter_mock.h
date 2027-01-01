#pragma once

#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

// Simulated energy meters for the host simulator (mock/power_meter_mock.yaml). They answer with the JSON
// layout of the real meters, so power_meter.cpp parses them as it does on the device.

struct PowerMeterMock
{
    esphome::power_meter::MeterType type;
    const char *name;
    const char *model;
    const char *host;
};

static const PowerMeterMock POWER_METER_MOCKS[] = {
    {esphome::power_meter::MeterType::SHELLY_GEN2, "shellypro3em-mock", "Pro3EM", "192.168.1.50"},
    {esphome::power_meter::MeterType::SHELLY_GEN1, "shellyem3-mock", "shellyem3", "192.168.1.51"},
    {esphome::power_meter::MeterType::HOMEWIZARD, "homewizard-mock", "kWh meter 3-phase", "192.168.1.52"},
};

// Other Shellies in the network, also ones that measure power. The search must not list them.
static const char *const POWER_METER_MOCK_OTHER_SHELLIES[] = {"shellydimmerg3-mock", "shelly1pmminig3-mock",
                                                              "shellyplugsg3-mock", "shellyprodm1pm-mock"};

static void power_meter_mock_discover(esphome::power_meter::PowerMeterClient &client)
{
    for (const char *name : POWER_METER_MOCK_OTHER_SHELLIES)
    {
        esphome::power_meter::FoundMeter other;
        other.type = esphome::power_meter::MeterType::SHELLY_GEN2;
        other.name = name;
        other.hostname = name;
        other.host = std::string(name) + ".local";
        client.add_found(other);
    }
    for (const auto &mock : POWER_METER_MOCKS)
    {
        esphome::power_meter::FoundMeter meter;
        meter.type = mock.type;
        meter.name = mock.name;
        meter.model = mock.model;
        meter.host = mock.host;
        meter.hostname = mock.name;
        client.add_found(meter);
    }
}

// Host of a simulated meter that answers with the raw HTTP answer in mock_power_meter_raw_answer.
static const char *const POWER_METER_MOCK_RAW_HOST = "192.168.1.60";

static bool power_meter_mock_fetch(esphome::power_meter::MeterType type, const std::string &host, const char *path,
                                   const std::string &raw_answer, float power, bool password, int &status, std::string &body)
{
    if (host == POWER_METER_MOCK_RAW_HOST)
    {
        status = esphome::power_meter::PowerMeterClient::FETCH_RAW;
        body = raw_answer;
        return true;
    }
    const PowerMeterMock *mock = nullptr;
    for (const auto &m : POWER_METER_MOCKS)
    {
        if (host == m.host)
            mock = &m;
    }
    if (mock == nullptr)
        return false;  // not simulated: use the network
    if (std::isnan(power) || power < 0)
    {
        status = 0;  // no answer
        body.clear();
        return true;
    }
    if (password)
    {
        status = 401;
        body = "Unauthorized";
        return true;
    }
    // A meter of another type answers this path with 404, as the real ones do.
    if (type != mock->type || strcmp(path, esphome::power_meter::PowerMeterClient::path_for(mock->type)) != 0)
    {
        status = 404;
        body = "Not Found";
        return true;
    }
    float a = power * 0.5f, b = power * 0.3f, c = power * 0.2f;
    char json[512];
    switch (mock->type)
    {
    case esphome::power_meter::MeterType::SHELLY_GEN2:
        snprintf(json, sizeof(json),
                 "{\"ble\":{},\"cloud\":{\"connected\":false},\"em:0\":{\"id\":0,\"a_current\":%.3f,"
                 "\"a_voltage\":230.1,\"a_act_power\":%.1f,\"b_act_power\":%.1f,\"c_act_power\":%.1f,"
                 "\"total_current\":%.3f,\"total_act_power\":%.3f,\"total_aprt_power\":%.3f},"
                 "\"emdata:0\":{\"id\":0,\"total_act\":12345.6},\"sys\":{\"uptime\":1000}}",
                 a / 230.0f, a, b, c, power / 230.0f, power, power * 1.05f);
        break;
    case esphome::power_meter::MeterType::SHELLY_GEN1:
        snprintf(json, sizeof(json),
                 "{\"wifi_sta\":{\"connected\":true},\"emeters\":[{\"power\":%.2f,\"pf\":0.9,\"voltage\":230.1,"
                 "\"is_valid\":true},{\"power\":%.2f,\"is_valid\":true},{\"power\":%.2f,\"is_valid\":true}],"
                 "\"total_power\":%.2f,\"uptime\":1000}",
                 a, b, c, power);
        break;
    default:
        snprintf(json, sizeof(json),
                 "{\"wifi_ssid\":\"mock\",\"wifi_strength\":80,\"total_power_import_kwh\":1234.5,"
                 "\"active_power_w\":%.0f,\"active_power_l1_w\":%.0f,\"active_power_l2_w\":%.0f,"
                 "\"active_power_l3_w\":%.0f}",
                 power, a, b, c);
        break;
    }
    status = 200;
    body = json;
    return true;
}
