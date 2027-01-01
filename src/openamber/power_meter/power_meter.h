#pragma once

#include "esphome/components/socket/ipv4_resolve.h"
#include "esphome/components/socket/socket.h"
#include "esphome/core/component.h"
#include "esphome/core/defines.h"

#include <array>
#include <cmath>
#include <functional>
#include <memory>
#include <string>

#if defined(USE_ESP32) && defined(USE_POWER_METER_DISCOVERY)
struct mdns_search_once_s;
#endif

namespace esphome::power_meter {

/// Kind of meter, which decides the HTTP path and the JSON layout. The values are the option indexes of
/// power_meter_type_select (power_meter_package/power_meter_common.yaml), so they must not change.
enum class MeterType : uint8_t {
  NONE = 0,
  SHELLY_GEN1 = 1,  // Shelly 3EM, EM, 1PM, Plug S (GET /status)
  SHELLY_GEN2 = 2,  // Shelly Gen2/Gen3/Gen4: Pro 3EM, 3EM-63, Pro EM, EM Gen3, PM Mini, Plus 1PM (GET /rpc/Shelly.GetStatus)
  HOMEWIZARD = 3,   // HomeWizard kWh meter, P1 meter, Energy Socket with the local API v1 on (GET /api/v1/data)
};

enum class MeterStatus : uint8_t {
  NOT_CONFIGURED,  // no meter chosen
  WAITING,         // chosen, no answer yet
  OK,              // last request gave a power value
  OFFLINE,         // no connection or no answer
  AUTH_REQUIRED,   // the meter asks for a password (HTTP 401)
  BAD_RESPONSE,    // an answer without the expected power value
};

#ifdef USE_POWER_METER_DISCOVERY
/// A meter found by a search.
struct FoundMeter {
  MeterType type{MeterType::NONE};
  std::string name;      // mDNS instance name, e.g. "shellypro3em-c8f09e8a1b2c"
  std::string model;     // model from the TXT record (Shelly app, HomeWizard product name), may be empty
  std::string host;      // IPv4 address, with ":port" when the port is not 80
  std::string hostname;  // mDNS hostname without ".local", used to find the meter again after an IP change
};

/// Found meters kept per search. The Energiemeter page shows them all without scrolling, so keep it small.
static constexpr size_t DISCOVERY_LIMIT = 3;
/// A search sends its mDNS queries in rounds, so a meter that missed the first one still shows up.
static constexpr uint32_t DISCOVERY_MS = 10000;
#endif
/// A reading counts as current this long; after that the power source falls back to the estimate.
static constexpr uint32_t READING_TIMEOUT_MS = 60000;

class PowerMeterClient : public Component {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::AFTER_WIFI; }

  /// Meter to poll. NONE or an empty host stops polling. A change starts over with a fresh request.
  void set_meter(MeterType type, const std::string &host, const std::string &hostname);
  void set_poll_interval(uint32_t ms) { this->poll_interval_ms_ = ms; }

  MeterType type() const { return this->type_; }
  const std::string &host() const { return this->host_; }
  MeterStatus status() const;
  /// Last power value in W, also when it is no longer current (see fresh()).
  float last_power() const { return this->power_; }
  /// Power in W, NAN without a current reading.
  float power() const { return this->fresh() ? this->power_ : NAN; }
  bool fresh() const;
  /// Power in W of one phase (L1..L3) or channel, 1..3; 0 is the total. NAN without a current reading or when the
  /// meter has no such channel.
  float channel_power(uint8_t channel) const;
  /// Age of the last reading in ms, 0 without one.
  uint32_t reading_age_ms() const;

#ifdef USE_POWER_METER_DISCOVERY
  /// Starts a search for meters on the network; earlier results are dropped.
  void begin_discovery();
  bool is_discovering() const { return this->discovering_; }
  unsigned discovery_seconds() const;
  const std::array<FoundMeter, DISCOVERY_LIMIT> &found() const { return this->found_; }
  size_t found_count() const { return this->found_count_; }
  /// Adds a meter to the search results (mDNS, or the simulator's mock meters). Ignored when it is a Shelly that is
  /// not an energy meter (relay, dimmer, plug), when it is already listed or when the list is full.
  void add_found(const FoundMeter &meter);
  /// Called with the new address when the meter's hostname resolves to another IP than the stored one
  /// (after a DHCP change), so the caller can store it.
  void set_on_host_changed(std::function<void(const std::string &)> &&callback) {
    this->on_host_changed_ = std::move(callback);
  }
#endif

  /// Simulator: answers a request instead of the network. Returns true with an HTTP status and body for
  /// the hosts it serves, false to use the network. Status 0 is a meter that does not answer, FETCH_RAW a body that
  /// holds the whole HTTP answer including its headers.
  static constexpr int FETCH_RAW = -1;
  using FetchOverride =
      std::function<bool(MeterType type, const std::string &host, const char *path, int &status, std::string &body)>;
  void set_fetch_override(FetchOverride &&fetch) { this->fetch_override_ = std::move(fetch); }

  /// HTTP path that returns the power of a meter type.
  static const char *path_for(MeterType type);
  /// Phases or channels of which the power is kept separately.
  static constexpr size_t CHANNELS = 3;
  /// Power in W of all phases/channels together from a meter's JSON answer, and of each of the first three (NAN when
  /// the answer has none). False when the answer has no total.
  static bool parse_power(MeterType type, const char *body, size_t len, float &power, float (&channels)[CHANNELS]);

 protected:
  enum class State : uint8_t { IDLE, RESOLVING, CONNECTING, READING };

  void start_request_();
  void poll_resolving_();
  void poll_connecting_();
  void poll_reading_();
  void finish_response_();
  void handle_answer_(int status, const char *body, size_t len);
  void fail_(const char *what, int err);
  void reject_(MeterStatus status);
  void free_response_() { std::string().swap(this->response_); }
  void close_();
#ifdef USE_POWER_METER_DISCOVERY
  void poll_discovery_();
  void poll_host_lookup_();
  void start_host_lookup_();
#endif

  MeterType type_{MeterType::NONE};
  std::string host_;      // as configured, "ip[:port]" or "name[:port]"
  std::string connect_host_;  // host part of host_, kept stable while a lookup is pending
  uint16_t port_{80};
  uint32_t poll_interval_ms_{5000};
  uint32_t request_timeout_ms_{4000};

  State state_{State::IDLE};
  uint32_t state_start_ms_{0};
  uint32_t last_request_ms_{0};
  bool request_pending_{true};  // poll right away instead of waiting a full interval
  bool resolve_dirty_{false};   // the host changed: drop the stored address before the next lookup
  socket::Ipv4Resolve resolve_;
  bool lookup_running_{false};  // started, and its result has not come in yet
  uint32_t lookup_started_ms_{0};
  std::unique_ptr<socket::Socket> sock_;
  std::string request_;
  size_t request_offset_{0};
  std::string response_;

  float power_{NAN};
  float channel_power_[CHANNELS]{NAN, NAN, NAN};
  uint32_t received_ms_{0};
  bool has_reading_{false};
  MeterStatus last_result_{MeterStatus::NOT_CONFIGURED};
  uint8_t failures_{0};

#ifdef USE_POWER_METER_DISCOVERY
  std::string hostname_;  // mDNS hostname, may be empty
  bool discovering_{false};
  uint32_t discovery_started_ms_{0};
  uint8_t discovery_round_{0};
  std::array<FoundMeter, DISCOVERY_LIMIT> found_;
  size_t found_count_{0};
  bool host_lookup_stale_{false};  // the meter changed while its hostname was looked up
  uint32_t last_host_lookup_ms_{0};
  std::function<void(const std::string &)> on_host_changed_;

#ifdef USE_ESP32
  // Pending mDNS queries of a search round: _shelly._tcp, _hwenergy._tcp, _http._tcp.
  std::array<mdns_search_once_s *, 3> searches_{};
  bool searches_done_[3]{};
  // A results list per query, kept until all three are in so they can be merged in a fixed order.
  std::array<void *, 3> search_results_{};
  mdns_search_once_s *host_lookup_{nullptr};
#endif
#endif

  FetchOverride fetch_override_;
};

}  // namespace esphome::power_meter
