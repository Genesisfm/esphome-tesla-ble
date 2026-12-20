#pragma once

#include <cstdint>

namespace esphome {
namespace tesla_ble_vehicle {

// Volatile EMS lease. Never restore an authorization or a higher setpoint from flash.
class EmsChargeWatchdog {
 public:
  static constexpr int FALLBACK_AMPS = 6;
  static constexpr int MAX_AMPS = 16;
  static constexpr uint32_t TIMEOUT_MS = 30000;
  static constexpr uint32_t RECOVERY_MS = 30000;
  static constexpr uint32_t RECOVERY_GAP_MS = 15000;
  static constexpr uint32_t OBSERVATION_MS = 30000;
  static constexpr uint32_t RETRY_MS = 10000;

  void expire(uint32_t now) {
    if (receiving_ && now - last_ >= TIMEOUT_MS) revoke();
  }
  void revoke() { receiving_ = false; armed_ = false; }
  // Sequence is a strictly increasing positive EMS generation (not a HA timer).
  // Invalid, duplicate and reordered messages never renew the lease.
  bool heartbeat(uint32_t now, int32_t sequence, int amps) {
    expire(now);
    if (sequence <= last_sequence_ || amps < FALLBACK_AMPS || amps > MAX_AMPS)
      return false;
    last_sequence_ = sequence;
    if (!receiving_ || (!armed_ && now - last_ > RECOVERY_GAP_MS)) {
      receiving_ = true;
      armed_ = false;
      first_ = now;
    }
    last_ = now;
    cap_ = amps;
    if (now - first_ >= RECOVERY_MS) armed_ = true;
    return true;
  }
  bool active(uint32_t now) const {
    return armed_ && receiving_ && now - last_ < TIMEOUT_MS;
  }
  int cap(uint32_t now) const { return active(now) ? cap_ : FALLBACK_AMPS; }
  int age_seconds(uint32_t now) const {
    return receiving_ ? static_cast<int>((now - last_) / 1000U) : -1;
  }
  void clear_observation() { observed_ = false; }
  void observe(uint32_t now, int requested, int actual, bool charging, bool dc) {
    observed_ = requested >= 0 && requested <= 100 && actual >= 0 && actual <= 100 && !dc;
    observed_at_ = now;
    requested_ = requested;
    actual_ = actual;
    charging_ = charging || actual > 0;
    ++observation_generation_;
  }
  bool fresh(uint32_t now) const { return observed_ && now - observed_at_ < OBSERVATION_MS; }
  bool confirmed(uint32_t now) const {
    return fresh(now) && requested_ <= cap(now) && actual_ <= cap(now);
  }
  bool permit(uint32_t now, int requested) const {
    if (requested < 0 || requested > cap(now)) return false;
    if (active(now) || requested == 0) return true;
    // During fallback no increase, including below 6 A, and no guessing from stale data.
    return fresh(now) && requested <= requested_;
  }
  bool needs_write(uint32_t now) const {
    return fresh(now) && charging_ && requested_ > cap(now) &&
        (!attempted_ || (observation_generation_ != attempted_generation_ &&
                         now - attempted_at_ >= RETRY_MS));
  }
  void mark_attempt(uint32_t now) {
    attempted_ = true;
    attempted_at_ = now;
    attempted_generation_ = observation_generation_;
  }

 private:
  bool receiving_{false}, armed_{false}, observed_{false}, attempted_{false}, charging_{false};
  uint32_t first_{0}, last_{0}, observed_at_{0}, attempted_at_{0};
  uint32_t observation_generation_{0}, attempted_generation_{0};
  int32_t last_sequence_{0};
  int cap_{FALLBACK_AMPS}, requested_{0}, actual_{0};
};

}  // namespace tesla_ble_vehicle
}  // namespace esphome
