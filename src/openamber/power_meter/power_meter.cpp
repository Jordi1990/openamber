#include "power_meter.h"

#include "esphome/components/json/json_util.h"

#include <ArduinoJson.h>
#include "esphome/components/network/util.h"
#include "esphome/core/application.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

#include <cctype>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <strings.h>

#if defined(USE_ESP32) && defined(USE_POWER_METER_DISCOVERY)
#include "mdns.h"
#endif

namespace esphome::power_meter {

static const char *const TAG = "power_meter";

// A Shelly.GetStatus answer is 2-4 kB; anything far beyond this is not a meter. The buffer only exists
// during a request.
static constexpr size_t MAX_RESPONSE = 16384;
// A lookup that gave no result for this long is given up by the DNS client, so it cannot give one any more.
static constexpr uint32_t LOOKUP_ABANDONED_MS = 30000;
#ifdef USE_POWER_METER_DISCOVERY
// After this many failed requests in a row the meter's hostname is looked up again (its IP may have changed).
static constexpr uint8_t HOST_LOOKUP_AFTER_FAILURES = 3;
static constexpr uint32_t HOST_LOOKUP_INTERVAL_MS = 60000;
#endif

// ── Answer parsing ──

const char *PowerMeterClient::path_for(MeterType type) {
  switch (type) {
    case MeterType::SHELLY_GEN1:
      return "/status";
    case MeterType::SHELLY_GEN2:
      return "/rpc/Shelly.GetStatus";
    case MeterType::HOMEWIZARD:
      return "/api/v1/data";
    default:
      return "/";
  }
}

static bool read_number(JsonVariantConst value, float &out) {
  if (!value.is<float>())
    return false;
  out = value.as<float>();
  return !std::isnan(out);
}

// Gen1: emeters[] (3EM, EM) or meters[] (1PM, Plug S), each with "power". total_power on the 3EM.
static constexpr size_t CHANNELS = PowerMeterClient::CHANNELS;

static bool parse_shelly_gen1(JsonObjectConst root, float &power, float (&channels)[CHANNELS]) {
  JsonArrayConst list = root["emeters"].as<JsonArrayConst>();
  if (list.isNull() || list.size() == 0)
    list = root["meters"].as<JsonArrayConst>();
  // The meter marks a channel that does not measure; its power, and so the total, is then wrong. meters[] has no
  // such mark.
  for (JsonVariantConst meter : list) {
    if (meter["is_valid"].is<bool>() && !meter["is_valid"].as<bool>())
      return false;
  }
  for (size_t i = 0; i < CHANNELS && i < list.size(); i++)
    read_number(list[i]["power"], channels[i]);
  if (read_number(root["total_power"], power))
    return true;
  if (list.isNull() || list.size() == 0)
    return false;
  float sum = 0;
  for (JsonVariantConst meter : list) {
    float p;
    if (!read_number(meter["power"], p))
      return false;
    sum += p;
  }
  power = sum;
  return true;
}

// Gen2+: "em:0" (three-phase: total_act_power), or per channel "em1:N" (act_power), "pm1:N" or "switch:N"
// (apower), which are added up.
static bool parse_shelly_gen2(JsonObjectConst root, float &power, float (&channels)[CHANNELS]) {
  JsonObjectConst em = root["em:0"].as<JsonObjectConst>();
  if (!em.isNull()) {
    static const char *const PHASES[CHANNELS] = {"a_act_power", "b_act_power", "c_act_power"};
    for (size_t i = 0; i < CHANNELS; i++)
      read_number(em[PHASES[i]], channels[i]);
    return read_number(em["total_act_power"], power);
  }
  static const struct {
    const char *prefix;
    const char *key;
  } KINDS[] = {{"em1:", "act_power"}, {"pm1:", "apower"}, {"switch:", "apower"}};
  for (const auto &kind : KINDS) {
    float sum = 0;
    bool any = false;
    for (JsonPairConst pair : root) {
      const char *key = pair.key().c_str();
      size_t prefix_len = strlen(kind.prefix);
      if (strncmp(key, kind.prefix, prefix_len) != 0)
        continue;
      JsonVariantConst value = pair.value()[kind.key];
      if (value.isUnbound())
        continue;  // no power measurement, e.g. a relay without one
      float p;
      // The meter reports null on a measurement error: a total without this channel would be too low.
      if (!read_number(value, p))
        return false;
      int id = atoi(key + prefix_len);
      if (id >= 0 && id < int(CHANNELS))
        channels[id] = p;
      sum += p;
      any = true;
    }
    if (any) {
      power = sum;
      return true;
    }
  }
  return false;
}

// HomeWizard API v1: active_power_w, the total of all phases, and active_power_l1_w .. _l3_w.
static const char *const HOMEWIZARD_PHASES[CHANNELS] = {"active_power_l1_w", "active_power_l2_w", "active_power_l3_w"};

static bool parse_homewizard(JsonObjectConst root, float &power, float (&channels)[CHANNELS]) {
  for (size_t i = 0; i < CHANNELS; i++)
    read_number(root[HOMEWIZARD_PHASES[i]], channels[i]);
  return read_number(root["active_power_w"], power);
}

// Only the power fields of an answer are kept while parsing, so a few kB of status JSON (WiFi, cloud, energy
// counters) costs a few hundred bytes of heap instead of a full document.
static void build_filter(MeterType type, JsonDocument &filter) {
  switch (type) {
    case MeterType::SHELLY_GEN1:
      filter["total_power"] = true;
      filter["emeters"][0]["power"] = true;
      filter["emeters"][0]["is_valid"] = true;
      filter["meters"][0]["power"] = true;
      break;
    case MeterType::SHELLY_GEN2:
      for (const char *key : {"total_act_power", "a_act_power", "b_act_power", "c_act_power", "act_power", "apower"})
        filter["*"][key] = true;
      break;
    case MeterType::HOMEWIZARD:
      filter["active_power_w"] = true;
      for (const char *key : HOMEWIZARD_PHASES)
        filter[key] = true;
      break;
    default:
      break;
  }
}

bool PowerMeterClient::parse_power(MeterType type, const char *body, size_t len, float &power,
                                   float (&channels)[CHANNELS]) {
  for (float &channel : channels)
    channel = NAN;
  JsonDocument filter;
  build_filter(type, filter);
  JsonDocument doc;
  if (deserializeJson(doc, body, len, DeserializationOption::Filter(filter)) != DeserializationError::Ok)
    return false;
  JsonObjectConst root = doc.as<JsonObjectConst>();
  if (root.isNull())
    return false;
  switch (type) {
    case MeterType::SHELLY_GEN1:
      return parse_shelly_gen1(root, power, channels);
    case MeterType::SHELLY_GEN2:
      return parse_shelly_gen2(root, power, channels);
    case MeterType::HOMEWIZARD:
      return parse_homewizard(root, power, channels);
    default:
      return false;
  }
}

// ── Configuration and state ──

void PowerMeterClient::setup() {}

void PowerMeterClient::dump_config() {
  ESP_LOGCONFIG(TAG, "Power meter: type %u, host '%s'", (unsigned) this->type_, this->host_.c_str());
}

void PowerMeterClient::set_meter(MeterType type, const std::string &host, const std::string &hostname) {
#ifdef USE_POWER_METER_DISCOVERY
  if (hostname != this->hostname_ || host != this->host_) {
    // A lookup still running is for the previous meter; its address must not replace the new one.
    this->host_lookup_stale_ = true;
    this->last_host_lookup_ms_ = 0;
  }
  this->hostname_ = hostname;
#endif
  if (type == this->type_ && host == this->host_)
    return;
  ESP_LOGI(TAG, "Meter: type %u, host '%s'", (unsigned) type, host.c_str());
  this->close_();
  this->free_response_();
  this->type_ = type;
  this->host_ = host;
  this->has_reading_ = false;
  this->power_ = NAN;
  this->received_ms_ = 0;
  this->failures_ = 0;
  this->last_result_ = MeterStatus::WAITING;
  this->request_pending_ = true;
  this->resolve_dirty_ = true;
}

float PowerMeterClient::channel_power(uint8_t channel) const {
  if (channel == 0)
    return this->power();
  return channel <= CHANNELS && this->fresh() ? this->channel_power_[channel - 1] : NAN;
}

MeterStatus PowerMeterClient::status() const {
  if (this->type_ == MeterType::NONE || this->host_.empty())
    return MeterStatus::NOT_CONFIGURED;
  if (this->last_result_ == MeterStatus::OK && !this->fresh())
    return MeterStatus::OFFLINE;
  return this->last_result_;
}

bool PowerMeterClient::fresh() const {
  return this->has_reading_ && millis() - this->received_ms_ < READING_TIMEOUT_MS;
}

uint32_t PowerMeterClient::reading_age_ms() const {
  return this->has_reading_ ? millis() - this->received_ms_ : 0;
}

// ── Polling ──

void PowerMeterClient::loop() {
#ifdef USE_POWER_METER_DISCOVERY
  this->poll_discovery_();
  this->poll_host_lookup_();
#endif
  if (this->type_ == MeterType::NONE || this->host_.empty()) {
    this->close_();
    return;
  }
  switch (this->state_) {
    case State::IDLE:
      if (this->request_pending_ || millis() - this->last_request_ms_ >= this->poll_interval_ms_)
        this->start_request_();
      break;
    case State::RESOLVING:
      this->poll_resolving_();
      break;
    case State::CONNECTING:
      this->poll_connecting_();
      break;
    case State::READING:
      this->poll_reading_();
      break;
  }
}

void PowerMeterClient::start_request_() {
  this->request_pending_ = false;
  this->last_request_ms_ = millis();
  const char *path = path_for(this->type_);

  if (this->fetch_override_) {
    int status = 0;
    std::string body;
    if (this->fetch_override_(this->type_, this->host_, path, status, body)) {
      if (status == 0) {
        this->fail_("No answer", ETIMEDOUT);
      } else if (status == FETCH_RAW) {
        this->response_ = std::move(body);
        this->finish_response_();
      } else {
        this->handle_answer_(status, body.data(), body.size());
      }
      return;
    }
  }
  if (!network::is_connected()) {
    this->fail_("Network down", 0);
    return;
  }

  // "host[:port]"
  std::string host = this->host_;
  uint16_t port = 80;
  size_t colon = host.rfind(':');
  if (colon != std::string::npos) {
    int p = atoi(host.c_str() + colon + 1);
    if (p > 0 && p < 65536)
      port = uint16_t(p);
    host.resize(colon);
  }
  if (this->resolve_dirty_ || host != this->connect_host_ || port != this->port_) {
    // A lookup still running for the old host would store its address as that of the new one: first let it end.
    if (this->lookup_running_ && !this->resolve_.ready() && !this->resolve_.consume_failure() &&
        millis() - this->lookup_started_ms_ < LOOKUP_ABANDONED_MS) {
      this->request_pending_ = true;
      return;
    }
    this->lookup_running_ = false;
    this->resolve_.forget();
    if (this->resolve_.ready())
      return;
    this->resolve_dirty_ = false;
    this->connect_host_ = host;
    this->port_ = port;
  }

  this->request_ = "GET ";
  this->request_ += path;
  this->request_ += " HTTP/1.0\r\nHost: ";
  this->request_ += host;
  this->request_ += "\r\nAccept: application/json\r\nConnection: close\r\n\r\n";
  this->request_offset_ = 0;
  this->response_.clear();
  this->state_ = State::RESOLVING;
  this->state_start_ms_ = millis();
  this->poll_resolving_();
}

void PowerMeterClient::poll_resolving_() {
  if (this->resolve_.consume_failure()) {
    this->lookup_running_ = false;
    this->fail_("Host lookup failed", 0);
    return;
  }
  this->resolve_.start(this->connect_host_.c_str(), this->port_, TAG);
  if (!this->resolve_.ready()) {
    if (!this->lookup_running_) {
      this->lookup_running_ = true;
      this->lookup_started_ms_ = millis();
    }
    if (millis() - this->state_start_ms_ > this->request_timeout_ms_)
      this->fail_("Host lookup timed out", ETIMEDOUT);
    return;
  }
  this->lookup_running_ = false;
  struct sockaddr_storage dest;
  socklen_t dest_len =
      this->resolve_.to_sockaddr(reinterpret_cast<struct sockaddr *>(&dest), sizeof(dest), this->port_);
  if (dest_len == 0) {
    this->fail_("No address", 0);
    return;
  }
  this->sock_ = socket::socket(dest.ss_family, SOCK_STREAM, IPPROTO_TCP);
  if (this->sock_ == nullptr) {
    this->fail_("Socket create failed", errno);
    return;
  }
  this->sock_->setblocking(false);
  this->state_ = State::CONNECTING;
  this->state_start_ms_ = millis();
  if (this->sock_->connect(reinterpret_cast<struct sockaddr *>(&dest), dest_len) != 0 && errno != EINPROGRESS)
    this->fail_("Connect failed", errno);
}

void PowerMeterClient::poll_connecting_() {
  int err = 0;
  switch (socket::poll_connect(*this->sock_, err)) {
    case socket::ConnectPollResult::CONNECT_POLL_RESULT_PENDING:
      if (millis() - this->state_start_ms_ > this->request_timeout_ms_)
        this->fail_("Connect timed out", ETIMEDOUT);
      return;
    case socket::ConnectPollResult::CONNECT_POLL_RESULT_ERROR:
      this->fail_("Connect failed", err);
      return;
    default:
      break;
  }
  this->state_ = State::READING;
  this->poll_reading_();
}

void PowerMeterClient::poll_reading_() {
  // Send the request (small, normally in one write).
  while (this->request_offset_ < this->request_.size()) {
    ssize_t n = this->sock_->write(this->request_.data() + this->request_offset_,
                                   this->request_.size() - this->request_offset_);
    if (n > 0) {
      this->request_offset_ += n;
      continue;
    }
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
      break;
    this->fail_("Write failed", n < 0 ? errno : 0);
    return;
  }
  if (this->request_offset_ >= this->request_.size()) {
    uint8_t buf[512];
    for (;;) {
      ssize_t n = this->sock_->read(buf, sizeof(buf));
      if (n > 0) {
        if (this->response_.size() + n > MAX_RESPONSE) {
          this->close_();
          this->free_response_();
          ESP_LOGW(TAG, "Answer of %s too large", this->host_.c_str());
          this->reject_(MeterStatus::BAD_RESPONSE);
          return;
        }
        this->response_.append(reinterpret_cast<const char *>(buf), n);
        continue;
      }
      if (n == 0) {
        // HTTP/1.0 with Connection: close: the meter closes after the body.
        this->finish_response_();
        return;
      }
      if (errno != EAGAIN && errno != EWOULDBLOCK) {
        this->fail_("Read failed", errno);
        return;
      }
      break;
    }
  }
  if (millis() - this->state_start_ms_ > this->request_timeout_ms_)
    this->fail_("No answer", ETIMEDOUT);
}

// Removes chunked transfer encoding in place (a server may use it even for HTTP/1.0).
static bool dechunk(std::string &body) {
  std::string out;
  size_t pos = 0;
  for (;;) {
    size_t line_end = body.find("\r\n", pos);
    if (line_end == std::string::npos)
      return false;
    // Hex digits only, up to a chunk extension (";...") or padding. strtoul would also take a sign, and a size
    // near the maximum would wrap the position below, so the decoder could loop forever.
    size_t size = 0;
    size_t digits = 0;
    for (; isxdigit(static_cast<unsigned char>(body[pos + digits])); digits++) {
      size = size * 16 + parse_hex_char(body[pos + digits]);
      if (size > body.size())
        return false;
    }
    char after = body[pos + digits];
    if (digits == 0 || (after != '\r' && after != ';' && after != ' ' && after != '\t'))
      return false;
    pos = line_end + 2;
    if (size == 0)
      break;
    if (size > body.size() - pos)
      return false;
    out.append(body, pos, size);
    pos += size + 2;
  }
  body.swap(out);
  return true;
}

void PowerMeterClient::finish_response_() {
  this->close_();
  // Moved out, so the memory is released on every way out.
  std::string r = std::move(this->response_);
  this->free_response_();
  size_t header_end = r.find("\r\n\r\n");
  int status = 0;
  if (header_end == std::string::npos || sscanf(r.c_str(), "HTTP/%*d.%*d %d", &status) != 1) {
    ESP_LOGW(TAG, "No HTTP answer from %s", this->host_.c_str());
    this->reject_(MeterStatus::BAD_RESPONSE);
    return;
  }
  bool chunked = false;
  for (size_t line = r.find("\r\n"); line < header_end; line = r.find("\r\n", line + 2)) {
    static const char HEADER[] = "transfer-encoding:";
    if (strncasecmp(r.c_str() + line + 2, HEADER, sizeof(HEADER) - 1) == 0) {
      size_t end = r.find("\r\n", line + 2);
      std::string value = r.substr(line + 2 + sizeof(HEADER) - 1, end - line - 2 - (sizeof(HEADER) - 1));
      for (char &c : value)
        c = char(tolower(static_cast<unsigned char>(c)));
      chunked = value.find("chunked") != std::string::npos;
    }
  }
  r.erase(0, header_end + 4);
  if (chunked && !dechunk(r)) {
    ESP_LOGW(TAG, "Bad chunked answer from %s", this->host_.c_str());
    this->reject_(MeterStatus::BAD_RESPONSE);
    return;
  }
  this->handle_answer_(status, r.data(), r.size());
}

void PowerMeterClient::handle_answer_(int status, const char *body, size_t len) {
  this->state_ = State::IDLE;
  if (status == 401) {
    if (this->last_result_ != MeterStatus::AUTH_REQUIRED)
      ESP_LOGW(TAG, "%s asks for a password; only meters without one are supported", this->host_.c_str());
    this->reject_(MeterStatus::AUTH_REQUIRED);
    return;
  }
  float power;
  float channels[CHANNELS];
  if (status != 200 || !parse_power(this->type_, body, len, power, channels)) {
    if (this->last_result_ != MeterStatus::BAD_RESPONSE)
      ESP_LOGW(TAG, "No power value in the answer of %s (HTTP %d)", this->host_.c_str(), status);
    this->reject_(MeterStatus::BAD_RESPONSE);
    return;
  }
  // A reversed current clamp gives a negative value; the heat pump never feeds power back.
  this->power_ = fabsf(power);
  for (size_t i = 0; i < CHANNELS; i++)
    this->channel_power_[i] = fabsf(channels[i]);
  this->received_ms_ = millis();
  this->has_reading_ = true;
  if (this->last_result_ != MeterStatus::OK)
    ESP_LOGI(TAG, "Reading from %s: %.0f W", this->host_.c_str(), this->power_);
  this->last_result_ = MeterStatus::OK;
  this->failures_ = 0;
}

// An answer without a usable value. It can come from another device that got the meter's old IP address, so it counts
// as a failure for finding the meter again.
void PowerMeterClient::reject_(MeterStatus status) {
  this->last_result_ = status;
  this->resolve_dirty_ = true;
  if (this->failures_ < 255)
    this->failures_++;
#ifdef USE_POWER_METER_DISCOVERY
  if (this->failures_ >= HOST_LOOKUP_AFTER_FAILURES)
    this->start_host_lookup_();
#endif
}

void PowerMeterClient::fail_(const char *what, int err) {
  this->close_();
  this->free_response_();
  if (this->failures_ < 255)
    this->failures_++;
  if (this->last_result_ != MeterStatus::OFFLINE && this->failures_ >= 2)
    ESP_LOGW(TAG, "%s: %s (errno %d)", this->host_.c_str(), what, err);
  // A hostname is looked up again on the next request.
  this->resolve_dirty_ = true;
  // A missed answer is not offline yet: the last reading stays current for READING_TIMEOUT_MS (status()).
  this->last_result_ = this->fresh() ? MeterStatus::OK : MeterStatus::OFFLINE;
#ifdef USE_POWER_METER_DISCOVERY
  if (this->failures_ >= HOST_LOOKUP_AFTER_FAILURES)
    this->start_host_lookup_();
#endif
}

void PowerMeterClient::close_() {
  if (this->sock_ != nullptr) {
    this->sock_->close();
    this->sock_.reset();
  }
  this->state_ = State::IDLE;
}

#ifdef USE_POWER_METER_DISCOVERY
// ── Search (mDNS) ──

unsigned PowerMeterClient::discovery_seconds() const {
  uint32_t elapsed = millis() - this->discovery_started_ms_;
  return this->discovering_ && elapsed < DISCOVERY_MS ? (DISCOVERY_MS - elapsed + 999) / 1000 : 0;
}

// A Shelly's mDNS name is its model and MAC address, e.g. "shellypro3em-c8f09e8a1b2c". The energy meters are the EM
// models ("shellyem", "shellyem3", "shellyproem50", "shelly3em63g3", "shellyemminig4", ...) and the PM Mini. Not just
// "pm": that is also in relays and dimmers with power metering ("shelly1pmminig3", "shellyprodm1pm").
static bool is_shelly_energy_meter(const std::string &name) {
  std::string model = name.substr(0, name.find('-'));
  for (char &c : model)
    c = char(tolower(static_cast<unsigned char>(c)));
  if (model.compare(0, 6, "shelly") != 0)
    return false;
  return model.find("em", 6) != std::string::npos || model.compare(6, 6, "pmmini") == 0 ||
         model.compare(6, 10, "pluspmmini") == 0;
}

void PowerMeterClient::add_found(const FoundMeter &meter) {
  if (meter.type == MeterType::NONE || meter.host.empty())
    return;
  // Homes can have dozens of Shelly relays, dimmers and plugs, which would fill the list before the meter is in it.
  // One of those can still be used by entering its address in Home Assistant.
  if (meter.type != MeterType::HOMEWIZARD && !is_shelly_energy_meter(meter.name) &&
      !is_shelly_energy_meter(meter.hostname))
    return;
  for (size_t i = 0; i < this->found_count_; i++) {
    if (this->found_[i].host == meter.host || (!meter.name.empty() && this->found_[i].name == meter.name))
      return;
  }
  if (this->found_count_ >= DISCOVERY_LIMIT)
    return;
  this->found_[this->found_count_++] = meter;
}

#ifdef USE_ESP32
static const char *const SEARCH_SERVICES[3] = {"_shelly", "_hwenergy", "_http"};
// A query ends at this many answers. _shelly and _http also get answers from every other Shelly and web server, so
// leave room for those; the answers are freed as soon as the round is done.
static constexpr size_t SEARCH_MAX_RESULTS[3] = {40, 16, 40};
// Queries sent per round (bits are SEARCH_SERVICES indexes). _shelly and _http are never in the same round: every
// Gen2+ Shelly answers both, and a burst of answers from a home full of them overflows the mDNS receive queue.
static constexpr uint8_t SEARCH_ROUNDS[] = {0b011, 0b100, 0b011};

static const char *txt_value(const mdns_result_t *r, const char *key) {
  for (size_t i = 0; i < r->txt_count; i++) {
    if (r->txt[i].key != nullptr && strcasecmp(r->txt[i].key, key) == 0)
      return r->txt[i].value != nullptr ? r->txt[i].value : "";
  }
  return nullptr;
}

static std::string result_host(const mdns_result_t *r) {
  for (const mdns_ip_addr_t *a = r->addr; a != nullptr; a = a->next) {
    if (a->addr.type != ESP_IPADDR_TYPE_V4)
      continue;
    char text[24];
    snprintf(text, sizeof(text), IPSTR, IP2STR(&a->addr.u_addr.ip4));
    std::string host = text;
    if (r->port != 0 && r->port != 80)
      host += ":" + std::to_string(r->port);
    return host;
  }
  // No address in the answer: the hostname resolves through mDNS when polled.
  if (r->hostname != nullptr && r->hostname[0] != '\0')
    return std::string(r->hostname) + ".local";
  return "";
}
#endif

void PowerMeterClient::begin_discovery() {
  this->found_count_ = 0;
  for (auto &found : this->found_)
    found = FoundMeter{};
  this->discovering_ = true;
  this->discovery_started_ms_ = millis();
  this->discovery_round_ = 0;
}

void PowerMeterClient::poll_discovery_() {
  if (!this->discovering_)
    return;
  uint32_t elapsed = millis() - this->discovery_started_ms_;
#ifdef USE_ESP32
  bool pending = false;
  for (auto *search : this->searches_)
    pending |= search != nullptr;
  if (!pending && this->discovery_round_ < sizeof(SEARCH_ROUNDS) &&
      elapsed >= this->discovery_round_ * (DISCOVERY_MS / sizeof(SEARCH_ROUNDS))) {
    uint8_t services = SEARCH_ROUNDS[this->discovery_round_++];
    for (size_t i = 0; i < 3; i++) {
      this->searches_[i] = (services & (1 << i)) != 0
                               ? mdns_query_async_new(nullptr, SEARCH_SERVICES[i], "_tcp", MDNS_TYPE_PTR, 3000,
                                                      SEARCH_MAX_RESULTS[i], nullptr)
                               : nullptr;
      this->searches_done_[i] = this->searches_[i] == nullptr;
      this->search_results_[i] = nullptr;
    }
    pending = true;
  }
  if (pending) {
    bool all_done = true;
    for (size_t i = 0; i < 3; i++) {
      if (this->searches_done_[i])
        continue;
      mdns_result_t *results = nullptr;
      uint8_t count = 0;
      if (mdns_query_async_get_results(this->searches_[i], 0, &results, &count)) {
        this->search_results_[i] = results;
        this->searches_done_[i] = true;
        ESP_LOGD(TAG, "Search %s: %u answers", SEARCH_SERVICES[i], count);
      } else {
        all_done = false;
      }
    }
    if (all_done) {
      for (size_t i = 0; i < 3; i++) {
        for (auto *r = static_cast<mdns_result_t *>(this->search_results_[i]); r != nullptr; r = r->next) {
          FoundMeter meter;
          const char *name = r->instance_name != nullptr ? r->instance_name : (r->hostname ? r->hostname : "");
          meter.name = name;
          meter.hostname = r->hostname != nullptr ? r->hostname : "";
          meter.host = result_host(r);
          ESP_LOGV(TAG, "  %s (%s)", name, meter.host.c_str());
          if (i == 0) {
            meter.type = MeterType::SHELLY_GEN2;
            const char *app = txt_value(r, "app");
            meter.model = app != nullptr ? app : "";
          } else if (i == 1) {
            const char *enabled = txt_value(r, "api_enabled");
            if (enabled != nullptr && strcmp(enabled, "1") != 0) {
              ESP_LOGI(TAG, "%s: local API is off", name);
              continue;
            }
            meter.type = MeterType::HOMEWIZARD;
            const char *product = txt_value(r, "product_name");
            meter.model = product != nullptr ? product : "";
          } else {
            // The only way to find a Gen1 Shelly, and a second chance for a Gen2+ one that missed the _shelly query.
            if (strncasecmp(name, "shelly", 6) != 0)
              continue;
            const char *dash = strchr(name, '-');
            meter.model = dash != nullptr ? std::string(name, dash - name) : name;
            // The two Gen1 energy meters; all others are Gen2+.
            bool gen1 = strcasecmp(meter.model.c_str(), "shellyem") == 0 ||
                        strcasecmp(meter.model.c_str(), "shellyem3") == 0;
            meter.type = gen1 ? MeterType::SHELLY_GEN1 : MeterType::SHELLY_GEN2;
          }
          // An answer may come without the host and address records. A Shelly's hostname equals its instance name.
          if (meter.host.empty() && meter.type != MeterType::HOMEWIZARD && is_shelly_energy_meter(meter.name)) {
            meter.hostname = meter.name;
            meter.host = meter.name + ".local";
          }
          bool known = false;
          for (size_t f = 0; f < this->found_count_; f++)
            known |= !meter.hostname.empty() && this->found_[f].hostname == meter.hostname;
          if (!known)
            this->add_found(meter);
        }
        if (this->search_results_[i] != nullptr)
          mdns_query_results_free(static_cast<mdns_result_t *>(this->search_results_[i]));
        this->search_results_[i] = nullptr;
        if (this->searches_[i] != nullptr)
          mdns_query_async_delete(this->searches_[i]);
        this->searches_[i] = nullptr;
      }
      pending = false;
    }
  }
  if (!pending && elapsed >= DISCOVERY_MS)
    this->discovering_ = false;
#else
  // The simulator adds its mock meters with add_found().
  if (elapsed >= DISCOVERY_MS)
    this->discovering_ = false;
#endif
}

// ── Finding the meter again after an IP change ──

void PowerMeterClient::start_host_lookup_() {
#ifdef USE_ESP32
  if (this->hostname_.empty() || this->host_lookup_ != nullptr ||
      (this->last_host_lookup_ms_ != 0 && millis() - this->last_host_lookup_ms_ < HOST_LOOKUP_INTERVAL_MS))
    return;
  // Only for an IP address; a hostname is resolved on every request already.
  if (this->host_.find(".local") != std::string::npos)
    return;
  this->last_host_lookup_ms_ = millis();
  this->host_lookup_stale_ = false;
  this->host_lookup_ = mdns_query_async_new(this->hostname_.c_str(), nullptr, nullptr, MDNS_TYPE_A, 3000, 1, nullptr);
#endif
}

void PowerMeterClient::poll_host_lookup_() {
#ifdef USE_ESP32
  if (this->host_lookup_ == nullptr)
    return;
  mdns_result_t *results = nullptr;
  uint8_t count = 0;
  if (!mdns_query_async_get_results(this->host_lookup_, 0, &results, &count))
    return;
  mdns_query_async_delete(this->host_lookup_);
  this->host_lookup_ = nullptr;
  if (results == nullptr)
    return;
  if (this->host_lookup_stale_) {
    mdns_query_results_free(results);
    return;
  }
  std::string ip;
  for (const mdns_ip_addr_t *a = results->addr; a != nullptr && ip.empty(); a = a->next) {
    if (a->addr.type != ESP_IPADDR_TYPE_V4)
      continue;
    char text[24];
    snprintf(text, sizeof(text), IPSTR, IP2STR(&a->addr.u_addr.ip4));
    ip = text;
  }
  mdns_query_results_free(results);
  if (ip.empty())
    return;
  std::string host = ip;
  size_t colon = this->host_.rfind(':');
  if (colon != std::string::npos)
    host += this->host_.substr(colon);
  if (host == this->host_)
    return;
  ESP_LOGI(TAG, "%s moved from %s to %s", this->hostname_.c_str(), this->host_.c_str(), host.c_str());
  if (this->on_host_changed_)
    this->on_host_changed_(host);
  else
    this->set_meter(this->type_, host, this->hostname_);
#endif
}
#endif  // USE_POWER_METER_DISCOVERY

}  // namespace esphome::power_meter
