#include "test_helper.h"
#include "ems_charge_watchdog.h"

using namespace esphome::tesla_ble_vehicle;

static void arm(EmsChargeWatchdog &w, uint32_t t, int seq = 1) {
  for (int i = 0; i <= 3; ++i) {
    CHECK(w.heartbeat(t + i * 10000U, seq + i, 16));
    CHECK(w.active(t + i * 10000U) == (i == 3));
  }
}

static void test_boot_and_expiry() {
  EmsChargeWatchdog w;
  CHECK(w.cap(0) == 6);
  CHECK(!w.permit(0, 16));
  CHECK(!w.permit(0, 6));  // unknown current: do not increase
  CHECK(w.permit(0, 0));
  arm(w, 0);
  CHECK(w.permit(30000, 16));
  CHECK(!w.permit(30000, 17));
  CHECK(w.cap(59999) == 16);
  CHECK(w.cap(60000) == 6);
  w.expire(60000);
  CHECK(!w.heartbeat(61000, 4, 16));  // duplicate
  arm(w, 61000, 5);
}

static void test_recovery_and_revocation() {
  EmsChargeWatchdog w;
  CHECK(w.heartbeat(0, 1, 16));
  CHECK(!w.heartbeat(10000, 1, 16));
  CHECK(!w.heartbeat(10000, 2, 17));
  CHECK(w.heartbeat(20000, 2, 16));  // recovery gap restarts
  CHECK(w.heartbeat(30000, 3, 16));
  CHECK(w.heartbeat(40000, 4, 16));
  CHECK(!w.active(40000));
  CHECK(w.heartbeat(50000, 5, 16));
  CHECK(w.active(50000));
  CHECK(w.heartbeat(60000, 6, 8));
  CHECK(w.cap(60000) == 8);
  w.revoke();
  CHECK(w.cap(60000) == 6);
  CHECK(!w.heartbeat(61000, 6, 16));
  CHECK(w.heartbeat(62000, 7, 16));
  CHECK(!w.active(62000));
}

static void test_fallback_readback_and_retry() {
  EmsChargeWatchdog w;
  w.observe(0, 16, 16, true, false);
  CHECK(w.needs_write(0));
  CHECK(!w.confirmed(0));
  CHECK(w.permit(0, 6));
  w.mark_attempt(0);
  CHECK(!w.needs_write(10000));  // same receipt, not a readback
  w.observe(1000, 16, 16, true, false);
  CHECK(!w.needs_write(9999));
  CHECK(w.needs_write(10000));
  w.mark_attempt(10000);
  w.observe(11000, 6, 12, true, false);
  CHECK(!w.confirmed(11000));
  CHECK(!w.needs_write(11000)); // already requested 6; await measured decrease
  w.observe(12000, 6, 6, true, false);
  CHECK(w.confirmed(12000));
  CHECK(!w.needs_write(12000));
  CHECK(!w.confirmed(42000));  // stale
  w.observe(43000, 16, 16, true, false);  // external app raises the setpoint
  CHECK(w.needs_write(43000));
  w.clear_observation();
  CHECK(!w.needs_write(43000));
  CHECK(!w.confirmed(43000));
}

static void test_idle_lower_dc_and_unknown() {
  EmsChargeWatchdog w;
  w.observe(0, 16, 0, false, false);
  CHECK(!w.needs_write(0)); // no wake/command for a stopped session
  w.observe(1, 4, 4, true, false);
  CHECK(w.confirmed(1));
  CHECK(!w.permit(1, 6)); // never increase during fallback
  CHECK(w.permit(1, 3));
  w.observe(2, 16, 16, true, true);
  CHECK(!w.needs_write(2));
  CHECK(!w.confirmed(2));
  w.observe(3, -1, 16, true, false);
  CHECK(!w.needs_write(3));
  CHECK(!w.confirmed(3));
}

static void test_active_session_lease_loss() {
  EmsChargeWatchdog w;
  arm(w, 0);
  w.observe(59000, 16, 16, true, false);
  CHECK(!w.needs_write(59999));
  CHECK(w.permit(59999, 16));
  CHECK(w.needs_write(60000));
  CHECK(!w.permit(60000, 16));
  CHECK(w.permit(60000, 6));
  w.mark_attempt(60000);
  w.observe(61000, 6, 6, true, false);
  CHECK(w.confirmed(61000));
  CHECK(!w.needs_write(61000));
  arm(w, 62000, 5);
  CHECK(w.permit(92000, 16)); // recovery permits, but does not request, 16 A
  CHECK(!w.needs_write(92000));
}

static void test_millis_rollover() {
  EmsChargeWatchdog w;
  uint32_t t = UINT32_MAX - 20000U;
  arm(w, t);
  CHECK(w.active(t + 30000U));
  CHECK(!w.active(t + 60000U));
}

int main() {
  test_boot_and_expiry();
  test_recovery_and_revocation();
  test_fallback_readback_and_retry();
  test_idle_lower_dc_and_unknown();
  test_active_session_lease_loss();
  test_millis_rollover();
  return test_summary();
}
