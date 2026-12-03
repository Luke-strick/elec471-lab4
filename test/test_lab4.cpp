// Host-side tests for the lab4 sketch. The sketch files are compiled unmodified against the stubs in stubs/.
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <string>
#include <initializer_list>

#include "Arduino.h"
#include "../arduino/lab4/lab4.ino"
#include "../arduino/lab4/hw_timers.cpp"
#include "../arduino/lab4/control.cpp"
#include "../arduino/lab4/failsafe.cpp"
#include "../arduino/lab4/monitor.cpp"
#include "../arduino/lab4/logger.cpp"
#include "../arduino/lab4/test_replay.cpp"
#include "../arduino/lab4/CAN_data.h"

// ---------------------------------------------------------------------------
// Framework

// CAN ids from the interface definition, independent of the sketch's own definitions.
#define ID_INPUTS 0x512
#define ID_HAZARD_SINGLE 0x513
#define ID_HAZARD_DBC 0x514
#define ID_DISPLAY 0x101
#define ID_DASH 0x513

static std::string failLog;
static int failCount;
static int checkCount;

static void failf(const char *fmt, ...)
{
  char line[300];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(line, sizeof line, fmt, ap);
  va_end(ap);
  if (failCount < 20) {
    failLog += "      line ";
    failLog += line;
    failLog += "\n";
  }
  failCount++;
}

#define CHECK(c) do { checkCount++; if (!(c)) failf("%d: %s", __LINE__, #c); } while (0)
#define CHECK_EQ(a, b) do { checkCount++; long _a = (long)(a), _b = (long)(b); \
  if (_a != _b) failf("%d: %s == %s (got %ld, want %ld)", __LINE__, #a, #b, _a, _b); } while (0)

// Return every sketch global and every stub to its power-on value.
static void resetAll()
{
  cycle = 0;
  isrFlasher = {false, 0, false};
  faultMask = 0;
  checkedSet(throttle, 0);
  checkedSet(brake, 0);
  checkedSet(onePedal, 0);
  checkedSet(hazard, 0);
  onePedalSlowing = 0;
  lastRxCycle = 0;
  ctrlFlasher = {false, 0, false};
  displaySent = false;
  lastDisplayCycle = 0;
  ctrlMaxUs = 0;
  monFlashing = false;
  monLastPin = false;
  monLastChange = 0;
  monMismatch = 0;
  monMaxUs = 0;
  injectSel = 0;
  hControl = nullptr;
  hMonitor = nullptr;
  hFailSafe = nullptr;

  memset(fakePin, 0, sizeof fakePin);
  for (int i = 0; i < PIN_COUNT; i++) fakePinOverride[i] = -1;
  fakePinWrites = 0;
  fakeMicros = 0;
  fakeMicrosStep = 0;
  fakeDelayMs = 0;
  fakeDelayHook = nullptr;
  fakeTakesLeft = -1;
  Serial.out.clear();
  Serial.in.clear();
  fakeTasks.clear();
  fakeYields = 0;
  fakeNotifies = 0;
  fakeNotified.clear();
  fakeMutexTakes = 0;
  fakeMutexGives = 0;
  fakeMutexTakeFails = false;
  fakeCanRx.clear();
  fakeCanTx.clear();
  fakeCanSendResult = CAN_OK;
  memset(fakeMask, 0, sizeof fakeMask);
  memset(fakeFilt, 0, sizeof fakeFilt);
  fakeMode = -1;
  TCCR1A = TCCR1B = TIMSK1 = 0;
  OCR1A = TCNT1 = 0;
  TCCR3A = TCCR3B = TIMSK3 = 0;
  OCR3A = TCNT3 = 0;
  startTimer3();  // Timer3 is running, as after the control task's first run
}

// Timer3 model: 250 counts per ms (prescaler 64 at 16 MHz). Whenever the count passes OCR3A the
// compare interrupt runs and the count wraps (CTC). Each simulated cycle runs the control task
// right after the Timer1 release, so its TCNT3 restart comes first and Timer3 then counts for the
// whole period.
static const uint32_t kTimer3CountsPerMs = 250;

static void advanceTimer3(uint32_t ms)
{
  if (!(TIMSK3 & _BV(OCIE3A))) return;
  uint32_t count = TCNT3 + ms * kTimer3CountsPerMs;
  while (count > OCR3A) {
    count -= OCR3A + 1;
    watchdogExpired();
  }
  TCNT3 = count;
}

// One 10 ms cycle: interrupt body, control task, fail-safe task, monitor task, then Timer3
// counts the period.
static void step()
{
  timerTick();
  controlStep();
  failSafeStep();
  monitorStep();
  advanceTimer3(10);
}

static void pushFrame(unsigned long id, uint8_t len, std::initializer_list<uint8_t> bytes)
{
  FakeFrame f = {id, len, {0}};
  int i = 0;
  for (uint8_t b : bytes) f.data[i++] = b;
  fakeCanRx.push_back(f);
}

static void push512(uint8_t t, uint8_t b, uint8_t p, uint8_t len = 8)
{
  pushFrame(ID_INPUTS, len, {t, b, 0, 0, 0, p, 0, 0});
}

static void stepIn(uint8_t t, uint8_t b, uint8_t p)
{
  push512(t, b, p);
  step();
}

static void runIn(int n, uint8_t t, uint8_t b, uint8_t p)
{
  for (int i = 0; i < n; i++) stepIn(t, b, p);
}

static void pushHazard(uint8_t h) { pushFrame(ID_HAZARD_DBC, 1, {h}); }

static int lampOut() { return fakePin[LAMP_PIN]; }

static int sentCount(unsigned long id)
{
  int n = 0;
  for (const FakeFrame &f : fakeCanTx) if (f.id == id) n++;
  return n;
}

static bool isFailText(const FakeFrame &f)
{
  return f.len == DISPLAY_LEN && memcmp(f.data, "BRK FAIL", DISPLAY_LEN) == 0;
}

static int flashPattern(int idx) { return (idx / (FLASH_HALF_PERIOD_MS / CONTROL_PERIOD_MS)) % 2 == 0; }

// ---------------------------------------------------------------------------
// Requirements-based boundary tests

static void test_brake_boundary()
{
  const uint8_t v[] = {0, 1, 100, 101};
  const int lamp[] = {0, 1, 1, 1};
  const uint8_t mask[] = {0, 0, 0, F_BRAKE_RANGE};
  for (int i = 0; i < 4; i++) {
    resetAll();
    runIn(4, 0, v[i], 0);
    CHECK_EQ(lampOut(), lamp[i]);
    CHECK_EQ(faultMask, mask[i]);
  }
}

static void test_throttle_one_pedal_boundary()
{
  const uint8_t v[] = {29, 30, 31};
  const int lamp[] = {1, 0, 0};
  for (int i = 0; i < 3; i++) {
    resetAll();
    runIn(4, v[i], 0, 1);
    CHECK_EQ(lampOut(), lamp[i]);
    CHECK_EQ(onePedalSlowing, lamp[i]);
    CHECK_EQ(faultMask, 0);
  }
}

static void test_throttle_range_boundary()
{
  const uint8_t v[] = {100, 101};
  const int lamp[] = {0, 1};
  const uint8_t mask[] = {0, F_THROTTLE_RANGE};
  for (int i = 0; i < 2; i++) {
    resetAll();
    runIn(4, v[i], 0, 0);
    CHECK_EQ(lampOut(), lamp[i]);
    CHECK_EQ(faultMask, mask[i]);
  }
}

static void test_one_pedal_range_boundary()
{
  const uint8_t v[] = {0, 1, 2, 255};
  const int lamp[] = {0, 1, 1, 1};
  const uint8_t mask[] = {0, 0, F_ONEPEDAL_RANGE, F_ONEPEDAL_RANGE};
  for (int i = 0; i < 4; i++) {
    resetAll();
    runIn(4, 0, 0, v[i]);
    CHECK_EQ(lampOut(), lamp[i]);
    CHECK_EQ(faultMask, mask[i]);
  }
}

static void test_negative_values_wrap()
{
  resetAll();
  runIn(2, 0, (uint8_t)(int)-1.0f, 0);
  CHECK_EQ(faultMask, F_BRAKE_RANGE);
  resetAll();
  runIn(2, (uint8_t)(int)-1.0f, 0, 0);
  CHECK_EQ(faultMask, F_THROTTLE_RANGE);
  resetAll();
  runIn(2, (uint8_t)(int)-2.0f, 0, (uint8_t)(int)-7.0f);
  CHECK_EQ(faultMask, F_THROTTLE_RANGE | F_ONEPEDAL_RANGE);
}

static void test_multiple_range_faults()
{
  resetAll();
  stepIn(101, 101, 2);
  CHECK_EQ(faultMask, F_BRAKE_RANGE | F_THROTTLE_RANGE | F_ONEPEDAL_RANGE);
}

static void test_invalid_frame_does_not_refresh()
{
  resetAll();
  stepIn(0, 0, 0);
  stepIn(0, 101, 0);
  CHECK_EQ(brake.v, 0);
  CHECK_EQ(lastRxCycle, 1);
}

static void test_lamp_truth_table()
{
  const uint8_t bs[] = {0, 1};
  const uint8_t ps[] = {0, 1};
  const uint8_t ts[] = {0, 30};
  for (uint8_t b : bs) for (uint8_t p : ps) for (uint8_t t : ts) {
    resetAll();
    runIn(3, t, b, p);
    int want = (b > 0) || (p == 1 && t < 30);
    CHECK_EQ(lampOut(), want);
    CHECK_EQ(onePedalSlowing, (p == 1 && t < 30));
    CHECK_EQ(faultMask, 0);
  }
}

static void test_steady_state_no_fault()
{
  resetAll();
  runIn(300, 50, 0, 0);
  CHECK_EQ(faultMask, 0);
  CHECK_EQ(lampOut(), 0);
  runIn(300, 50, 20, 0);
  CHECK_EQ(faultMask, 0);
  CHECK_EQ(lampOut(), 1);
  CHECK_EQ(sentCount(ID_DISPLAY), 0);
}

static void test_latest_frame_wins_and_rx_bound()
{
  resetAll();
  push512(0, 0, 0);
  push512(0, 7, 0);
  step();
  CHECK_EQ(brake.v, 7);
  CHECK_EQ(lampOut(), 1);

  resetAll();
  for (int i = 0; i < CAN_RX_MAX_PER_CYCLE + 3; i++) push512(0, 0, 0);
  step();
  CHECK_EQ((long)fakeCanRx.size(), 3);
}

static void test_ignored_frames()
{
  resetAll();
  runIn(2, 0, 0, 0);
  pushFrame(0x100, 8, {0, 99, 0, 0, 0, 5, 0, 0});
  push512(0, 55, 0, INPUTS_MIN_LEN - 1);
  step();
  CHECK_EQ(brake.v, 0);
  CHECK_EQ(faultMask, 0);
}

// ---------------------------------------------------------------------------
// Fault latch and flashing

static void test_fault_latched_forever()
{
  resetAll();
  stepIn(0, 101, 0);
  uint8_t prev = faultMask;
  CHECK(prev != 0);
  for (int i = 0; i < 400; i++) {
    stepIn(0, 0, 0);
    CHECK_EQ(faultMask & prev, prev);
    CHECK_EQ(lampOut(), flashPattern(i + 1));
  }
  CHECK_EQ(faultMask, F_BRAKE_RANGE);
}

static void test_flash_timing()
{
  resetAll();
  runIn(3, 0, 0, 0);
  push512(0, 101, 0);
  step();
  CHECK_EQ(lampOut(), 1);
  for (int i = 1; i < 4 * (FLASH_HALF_PERIOD_MS / CONTROL_PERIOD_MS) + 7; i++) {
    stepIn(0, 0, 0);
    CHECK_EQ(lampOut(), flashPattern(i));
  }
  CHECK_EQ(faultMask, F_BRAKE_RANGE);
}

static void test_hazard_basic()
{
  resetAll();
  runIn(3, 0, 0, 0);
  pushHazard(1);
  push512(0, 0, 0);
  step();
  CHECK_EQ(faultMask, 0);
  CHECK_EQ(lampOut(), 1);
  for (int i = 1; i < 160; i++) {
    stepIn(0, 0, 0);
    CHECK_EQ(lampOut(), flashPattern(i));
    CHECK_EQ(faultMask, 0);
  }
  pushHazard(0);
  stepIn(0, 0, 0);
  CHECK_EQ(lampOut(), 0);
  runIn(120, 0, 0, 0);
  CHECK_EQ(lampOut(), 0);
  CHECK_EQ(faultMask, 0);
  pushHazard(1);
  stepIn(0, 0, 0);
  CHECK_EQ(lampOut(), 1);
}

static void test_hazard_off_resumes_normal()
{
  resetAll();
  runIn(2, 0, 30, 0);
  pushHazard(1);
  runIn(80, 0, 30, 0);
  pushHazard(0);
  stepIn(0, 30, 0);
  CHECK_EQ(lampOut(), 1);
  stepIn(0, 0, 0);
  CHECK_EQ(lampOut(), 0);
  CHECK_EQ(faultMask, 0);
}

static void test_hazard_invalid_value_flashes()
{
  const uint8_t v[] = {2, 0xFF};
  for (uint8_t h : v) {
    resetAll();
    runIn(2, 0, 0, 0);
    pushHazard(h);
    stepIn(0, 0, 0);
    CHECK_EQ(lampOut(), 1);
    runIn(60, 0, 0, 0);
    CHECK_EQ(lampOut(), 0);
    CHECK_EQ(faultMask, 0);
  }
}

static void test_hazard_frame_ids()
{
  resetAll();
  runIn(2, 0, 0, 0);
  pushFrame(ID_HAZARD_SINGLE, 1, {1});
  stepIn(0, 0, 0);
  CHECK_EQ(hazard.v, 1);
  CHECK_EQ(lampOut(), 1);

  resetAll();
  runIn(2, 0, 0, 0);
  pushFrame(ID_HAZARD_SINGLE, DISPLAY_LEN, {1, 'R', 'K', ' ', 'F', 'A', 'I', 'L'});
  stepIn(0, 0, 0);
  CHECK_EQ(hazard.v, 0);
  CHECK_EQ(lampOut(), 0);

  resetAll();
  runIn(2, 0, 0, 0);
  pushFrame(ID_HAZARD_DBC, 0, {1});
  stepIn(0, 0, 0);
  CHECK_EQ(hazard.v, 0);

  resetAll();
  runIn(2, 0, 0, 0);
  pushFrame(ID_HAZARD_DBC, DISPLAY_LEN, {1, 0, 0, 0, 0, 0, 0, 0});
  stepIn(0, 0, 0);
  CHECK_EQ(hazard.v, 1);
  CHECK_EQ(lampOut(), 1);
}

static void test_fault_during_hazard_keeps_phase()
{
  resetAll();
  runIn(2, 0, 0, 0);
  pushHazard(1);
  stepIn(0, 0, 0);
  CHECK_EQ(lampOut(), 1);
  const int faultAt = 55;
  for (int i = 1; i < faultAt; i++) {
    stepIn(0, 0, 0);
    CHECK_EQ(lampOut(), flashPattern(i));
  }
  stepIn(0, 101, 0);
  CHECK_EQ(faultMask, F_BRAKE_RANGE);
  CHECK_EQ(lampOut(), flashPattern(faultAt));
  for (int i = faultAt + 1; i < 230; i++) {
    stepIn(0, 0, 0);
    CHECK_EQ(lampOut(), flashPattern(i));
  }
  CHECK_EQ(faultMask, F_BRAKE_RANGE);
}

// ---------------------------------------------------------------------------
// Timeout, complement, monitor, watchdog, display

static void test_timeout_after_traffic()
{
  resetAll();
  stepIn(0, 0, 0);
  int lastRx = (int)cycle;
  for (int k = 1; k <= RX_TIMEOUT_MS / CONTROL_PERIOD_MS; k++) {
    step();
    CHECK_EQ(faultMask, 0);
  }
  CHECK_EQ((long)(cycle - lastRx) * CONTROL_PERIOD_MS, RX_TIMEOUT_MS);
  step();
  CHECK_EQ(faultMask, F_TIMEOUT);
  runIn(5, 0, 0, 0);
  CHECK_EQ(faultMask, F_TIMEOUT);
}

static void test_timeout_never_received()
{
  resetAll();
  for (int k = 1; k <= RX_TIMEOUT_MS / CONTROL_PERIOD_MS; k++) {
    step();
    CHECK_EQ(faultMask, 0);
  }
  step();
  CHECK_EQ(faultMask, F_TIMEOUT);
}

static void test_timeout_short_frames_do_not_refresh()
{
  resetAll();
  stepIn(0, 0, 0);
  for (int k = 1; k <= RX_TIMEOUT_MS / CONTROL_PERIOD_MS; k++) {
    push512(0, 0, 0, INPUTS_MIN_LEN - 1);
    step();
    CHECK_EQ(faultMask, 0);
  }
  push512(0, 0, 0, INPUTS_MIN_LEN - 1);
  step();
  CHECK_EQ(faultMask, F_TIMEOUT);
}

static void test_timeout_other_ids_do_not_refresh()
{
  resetAll();
  stepIn(0, 0, 0);
  for (int k = 0; k <= RX_TIMEOUT_MS / CONTROL_PERIOD_MS; k++) {
    pushFrame(0x300, 8, {0, 0, 0, 0, 0, 0, 0, 0});
    step();
  }
  CHECK_EQ(faultMask, F_TIMEOUT);
}

static void test_complement_corruption()
{
  volatile uint8_t *targets[] = {&throttle.v, &throttle.inv, &brake.v, &brake.inv,
                                 &onePedal.v, &onePedal.inv, &hazard.v, &hazard.inv};
  for (volatile uint8_t *t : targets) {
    resetAll();
    runIn(3, 10, 0, 0);
    CHECK_EQ(faultMask, 0);
    *t = *t ^ 0x10;
    step();
    CHECK((faultMask & F_COMPLEMENT) != 0);
  }
}

static void test_monitor_mismatch_limit()
{
  resetAll();
  runIn(2, 0, 0, 0);
  fakePinOverride[LAMP_PIN] = 1;
  for (int i = 0; i < MISMATCH_LIMIT_MS / CONTROL_PERIOD_MS; i++) {
    stepIn(0, 0, 0);
    CHECK_EQ(faultMask, 0);
  }
  stepIn(0, 0, 0);
  CHECK_EQ(faultMask, F_MONITOR);

  resetAll();
  runIn(2, 0, 20, 0);
  fakePinOverride[LAMP_PIN] = 0;
  for (int i = 0; i < MISMATCH_LIMIT_MS / CONTROL_PERIOD_MS; i++) {
    stepIn(0, 20, 0);
    CHECK_EQ(faultMask, 0);
  }
  stepIn(0, 20, 0);
  CHECK_EQ(faultMask, F_MONITOR);
}

static void test_monitor_mismatch_resets_on_match()
{
  resetAll();
  runIn(2, 0, 0, 0);
  for (int round = 0; round < 3; round++) {
    fakePinOverride[LAMP_PIN] = 1;
    runIn(MISMATCH_LIMIT_MS / CONTROL_PERIOD_MS, 0, 0, 0);
    fakePinOverride[LAMP_PIN] = -1;
    stepIn(0, 0, 0);
  }
  CHECK_EQ(faultMask, 0);
}

static void test_monitor_mode_transitions()
{
  const uint8_t brakes[] = {0, 1};
  const int offAfter[] = {20, 70};
  for (uint8_t b : brakes) for (int n : offAfter) {
    resetAll();
    runIn(3, 0, b, 0);
    pushHazard(1);
    runIn(n, 0, b, 0);
    CHECK_EQ(faultMask, 0);
    pushHazard(0);
    stepIn(0, b, 0);
    CHECK_EQ(lampOut(), b > 0);
    runIn(200, 0, b, 0);
    CHECK_EQ(faultMask, 0);
    CHECK_EQ(lampOut(), b > 0);
  }
}

static void test_monitor_fault_to_flash_transition_no_false_alarm()
{
  resetAll();
  runIn(3, 0, 20, 0);
  CHECK_EQ(lampOut(), 1);
  stepIn(0, 101, 0);
  runIn(300, 0, 0, 0);
  CHECK_EQ(faultMask, F_BRAKE_RANGE);
}

static void test_monitor_flash_stuck_pin()
{
  const int stuck[] = {0, 1};
  const int limit = (FLASH_HALF_PERIOD_MS + MISMATCH_LIMIT_MS) / CONTROL_PERIOD_MS;
  for (int v : stuck) {
    resetAll();
    runIn(3, 0, 0, 0);
    fakePinOverride[LAMP_PIN] = v;
    pushHazard(1);
    stepIn(0, 0, 0);
    for (int k = 1; k <= limit; k++) {
      stepIn(0, 0, 0);
      CHECK_EQ(faultMask, 0);
    }
    stepIn(0, 0, 0);
    CHECK_EQ(faultMask, F_MONITOR);
  }
}

static void test_watchdog_timer_setup()
{
  resetAll();
  hControl = (TaskHandle_t)1;
  hFailSafe = (TaskHandle_t)2;
  hMonitor = (TaskHandle_t)3;
  TCCR3A = TCCR3B = TIMSK3 = TIFR3 = 0;
  OCR3A = 0;
  TCNT3 = 1234;
  fakeTakesLeft = 1;
  try {
    TaskControl(nullptr);
  } catch (const FakeTaskExit &) {
  }
  CHECK(fakeNotified.size() == 2 && fakeNotified[0] == hFailSafe && fakeNotified[1] == hMonitor);
  CHECK_EQ(TIFR3, _BV(OCF3A));
  CHECK_EQ(TCCR3A, 0);
  CHECK_EQ(TCCR3B, _BV(WGM32) | _BV(CS31) | _BV(CS30));
  CHECK_EQ(TIMSK3, _BV(OCIE3A));
  CHECK_EQ(OCR3A, 4999);
  CHECK_EQ(TCNT3, 0);
  CHECK_EQ(TIMSK1, _BV(OCIE1A));
  CHECK_EQ(OCR1A, 2499);
}

static void test_watchdog_no_false_alarm()
{
  resetAll();
  for (int i = 0; i < 1000; i++) {
    stepIn(0, 0, 0);
    CHECK_EQ(faultMask, 0);
  }
  CHECK_EQ(lampOut(), 0);
}

static void test_watchdog_just_under_limit()
{
  resetAll();
  runIn(3, 0, 0, 0);
  TCNT3 = 4998;
  stepIn(0, 0, 0);
  CHECK_EQ(faultMask, 0);
  runIn(100, 0, 0, 0);
  CHECK_EQ(faultMask, 0);
}

static void test_watchdog_control_stops_timer1_running()
{
  resetAll();
  runIn(5, 0, 0, 0);
  push512(0, 0, 0);
  controlStep();
  for (int ms = 1; ms < 20; ms++) {
    advanceTimer3(1);
    if (ms % 10 == 0) {
      timerTick();
      monitorStep();
    }
    CHECK_EQ(faultMask, 0);
  }
  advanceTimer3(1);
  CHECK_EQ(faultMask, F_WATCHDOG);
  CHECK_EQ(lampOut(), 1);
}

static void test_watchdog_common_cause_timer1_stopped()
{
  resetAll();
  runIn(5, 0, 0, 0);
  push512(0, 0, 0);
  controlStep();
  uint32_t frozenCycle = cycle;
  for (int ms = 1; ms < 20; ms++) {
    advanceTimer3(1);
    CHECK_EQ(faultMask, 0);
  }
  advanceTimer3(1);
  CHECK_EQ(faultMask, F_WATCHDOG);
  CHECK_EQ(lampOut(), 1);
  CHECK_EQ(cycle, frozenCycle);
}

static void test_watchdog_after_trip()
{
  resetAll();
  runIn(5, 0, 0, 0);
  push512(0, 0, 0);
  controlStep();
  advanceTimer3(20);
  CHECK_EQ(faultMask, F_WATCHDOG);
  CHECK_EQ(lampOut(), 1);

  // Expiry e is one 20 ms countdown; the lamp holds for 25 expiries per phase.
  const int resumeAt = 61;
  for (int e = 2; e <= 110; e++) {
    int want = ((e - 1) / 25) % 2 == 0;
    int prev = ((e - 2) / 25) % 2 == 0;
    if (e >= resumeAt) {
      push512(0, 0, 0);
      TCNT3 = 1234;
      controlStep();
      CHECK_EQ(TCNT3, 1234);
      CHECK_EQ(lampOut(), prev);
    }
    advanceTimer3(20);
    CHECK_EQ(lampOut(), want);
    CHECK_EQ(faultMask & F_WATCHDOG, F_WATCHDOG);
  }
}

static void test_watchdog_isr_vector()
{
  resetAll();
  isr_TIMER3_COMPA_vect();
  CHECK_EQ(faultMask, F_WATCHDOG);
  CHECK_EQ(lampOut(), 1);
  CHECK_EQ(cycle, 0);
  CHECK_EQ(fakeNotifies, 0);
  CHECK_EQ(fakeYields, 0);
}

static void test_isr_glue_and_timer_setup()
{
  resetAll();
  hControl = (TaskHandle_t)1;
  hFailSafe = (TaskHandle_t)2;
  hMonitor = (TaskHandle_t)3;
  isr_TIMER1_COMPA_vect();
  CHECK_EQ(cycle, 1);
  CHECK_EQ(fakeNotifies, 1);
  CHECK(fakeNotified.size() == 1 && fakeNotified[0] == hControl);
  CHECK_EQ(fakeYields, 1);

  TIFR1 = 0;
  startTimer1();
  CHECK_EQ(TIFR1, _BV(OCF1A));
  CHECK_EQ(TCCR1A, 0);
  CHECK_EQ(TCCR1B, _BV(WGM12) | _BV(CS11) | _BV(CS10));
  CHECK_EQ(TIMSK1, _BV(OCIE1A));
  CHECK_EQ(OCR1A, 2499);
  CHECK_EQ(TCNT1, 0);
  CHECK_EQ(F_CPU / TIMER1_PRESCALER / (OCR1A + 1UL), 1000 / CONTROL_PERIOD_MS);
}

static void test_display_on_fault()
{
  resetAll();
  runIn(30, 0, 0, 0);
  CHECK_EQ((long)fakeCanTx.size(), 0);
  stepIn(0, 101, 0);
  CHECK_EQ(sentCount(ID_DISPLAY), 1);
  CHECK_EQ(sentCount(ID_DASH), 1);
  for (const FakeFrame &f : fakeCanTx) CHECK(isFailText(f));
  CHECK_EQ((long)fakeCanTx.size(), 2);
}

static void test_display_on_watchdog_fault()
{
  resetAll();
  runIn(5, 0, 0, 0);
  watchdogExpired();
  stepIn(0, 0, 0);
  CHECK_EQ(sentCount(ID_DISPLAY), 1);
  CHECK_EQ(sentCount(ID_DASH), 1);
}

static void test_display_from_monitor_fault_within_two_cycles()
{
  resetAll();
  runIn(2, 0, 0, 0);
  fakePinOverride[LAMP_PIN] = 1;
  runIn(MISMATCH_LIMIT_MS / CONTROL_PERIOD_MS + 1, 0, 0, 0);
  CHECK_EQ(faultMask, F_MONITOR);
  stepIn(0, 0, 0);
  CHECK_EQ(sentCount(ID_DISPLAY), 1);
  CHECK_EQ(sentCount(ID_DASH), 1);
}

static void test_display_resend_period()
{
  resetAll();
  stepIn(0, 101, 0);
  const int resend = DISPLAY_RESEND_MS / CONTROL_PERIOD_MS;
  for (int k = 1; k < resend; k++) {
    stepIn(0, 0, 0);
    CHECK_EQ(sentCount(ID_DISPLAY), 1);
  }
  stepIn(0, 0, 0);
  CHECK_EQ(sentCount(ID_DISPLAY), 2);
  CHECK_EQ(sentCount(ID_DASH), 2);
  for (int k = 1; k < resend; k++) stepIn(0, 0, 0);
  CHECK_EQ(sentCount(ID_DISPLAY), 2);
  stepIn(0, 0, 0);
  CHECK_EQ(sentCount(ID_DISPLAY), 3);
}

static void test_display_retry_on_send_failure()
{
  resetAll();
  fakeCanSendResult = CAN_FAILTX;
  stepIn(0, 101, 0);
  stepIn(0, 0, 0);
  stepIn(0, 0, 0);
  CHECK_EQ(sentCount(ID_DISPLAY), 3);
  fakeCanSendResult = CAN_OK;
  stepIn(0, 0, 0);
  CHECK_EQ(sentCount(ID_DISPLAY), 4);
  stepIn(0, 0, 0);
  CHECK_EQ(sentCount(ID_DISPLAY), 4);
}

static void test_failsafe_sends_with_control_dead()
{
  resetAll();
  runIn(5, 0, 0, 0);
  CHECK_EQ((long)fakeCanTx.size(), 0);
  push512(0, 0, 0);
  controlStep();
  for (int ms = 1; ms < WATCHDOG_LIMIT_MS; ms++) {
    advanceTimer3(1);
    failSafeStep();
    CHECK_EQ(faultMask, 0);
  }
  CHECK_EQ((long)fakeCanTx.size(), 0);
  advanceTimer3(1);
  CHECK_EQ(faultMask, F_WATCHDOG);
  failSafeStep();
  CHECK_EQ(sentCount(ID_DISPLAY), 1);
  CHECK_EQ(sentCount(ID_DASH), 1);
  for (const FakeFrame &f : fakeCanTx) CHECK(isFailText(f));
  CHECK_EQ((long)fakeCanTx.size(), 2);
  CHECK_EQ(fakeMutexTakes, fakeMutexGives);
}

static void test_failsafe_skips_when_bus_held()
{
  resetAll();
  runIn(3, 0, 0, 0);
  setFault(F_TIMEOUT);
  fakeMutexTakeFails = true;
  failSafeStep();
  failSafeStep();
  CHECK_EQ((long)fakeCanTx.size(), 0);
  CHECK(!displaySent);
  CHECK_EQ(fakeMutexTakes, fakeMutexGives);
  fakeMutexTakeFails = false;
  failSafeStep();
  CHECK_EQ(sentCount(ID_DISPLAY), 1);
  CHECK_EQ(sentCount(ID_DASH), 1);
  CHECK(displaySent);
  CHECK_EQ(fakeMutexTakes, fakeMutexGives);
}

static void test_failsafe_silent_without_fault()
{
  resetAll();
  runIn(50, 0, 0, 0);
  fakeMutexTakes = 0;
  fakeMutexGives = 0;
  for (int i = 0; i < 20; i++) failSafeStep();
  CHECK_EQ(fakeMutexTakes, 0);
  CHECK_EQ(fakeMutexGives, 0);
  CHECK_EQ((long)fakeCanTx.size(), 0);
  CHECK(!displaySent);
}

static void test_mutex_balanced()
{
  resetAll();
  runIn(5, 0, 0, 0);
  stepIn(0, 101, 0);
  runIn(120, 0, 0, 0);
  CHECK(fakeMutexTakes > 0);
  CHECK_EQ(fakeMutexTakes, fakeMutexGives);
}

static void test_exec_time_recorded()
{
  resetAll();
  fakeMicrosStep = 7;
  stepIn(0, 0, 0);
  CHECK_EQ(ctrlMaxUs, 7);
  CHECK_EQ(monMaxUs, 7);
}

// ---------------------------------------------------------------------------
// Setup, logging, fault injection

static void test_setup_configuration()
{
  resetAll();
  setup();
  CHECK_EQ(fakeMask[0], CAN_STD_ID_MASK);
  CHECK_EQ(fakeMask[1], CAN_STD_ID_MASK);
  const unsigned long want[] = {0x512, 0x513, 0x514, 0x512, 0x513, 0x514};
  for (int i = 0; i < 6; i++) CHECK_EQ(fakeFilt[i], want[i]);
  CHECK_EQ(fakeMode, MODE_NORMAL);
  CHECK_EQ((long)fakeTasks.size(), 4);
  if (fakeTasks.size() == 4) {
    CHECK(strcmp(fakeTasks[0].name, "Control") == 0 && fakeTasks[0].prio == 2 && fakeTasks[0].stack == 256);
    CHECK(strcmp(fakeTasks[1].name, "Monitor") == 0 && fakeTasks[1].prio == 1 && fakeTasks[1].stack == 160);
    CHECK(strcmp(fakeTasks[2].name, "Logger") == 0 && fakeTasks[2].prio == 0 && fakeTasks[2].stack == 192);
    CHECK(strcmp(fakeTasks[3].name, "FailSafe") == 0 && fakeTasks[3].prio == 3 && fakeTasks[3].stack == 160);
    CHECK(fakeTasks[3].prio > fakeTasks[0].prio);
    CHECK(fakeTasks[0].prio > fakeTasks[1].prio);
    CHECK(fakeTasks[1].prio > fakeTasks[2].prio);
    printf("      stacks (bytes): Control %u, Monitor %u, Logger %u, FailSafe %u\n",
           fakeTasks[0].stack, fakeTasks[1].stack, fakeTasks[2].stack, fakeTasks[3].stack);
  }
  CHECK(hControl != nullptr && hMonitor != nullptr && hFailSafe != nullptr);
  CHECK_EQ(lampOut(), 0);
}

static void test_log_line()
{
  resetAll();
  runIn(4, 20, 3, 1);
  fakeMicrosStep = 0;
  Serial.out.clear();
  logHeader();
  CHECK(Serial.out == "    cycle  throttle    brake  one_pedal   hazard     lamp  fault_mask  ctrl_max_us  mon_max_us\n");
  Serial.out.clear();
  logLine();
  CHECK(Serial.out == "        4        20        3          1        0        1           0            0           0\n");
  CHECK_EQ(fakeMutexTakes, fakeMutexGives);
}

static void test_inject_commands_parsed()
{
  resetAll();
  Serial.in = "xb";
  pollInjectCommands();
  CHECK_EQ(injectSel, 'b');
  CHECK(Serial.out == "INJECT b\n");
  Serial.out.clear();
  Serial.in = "h";
  pollInjectCommands();
  CHECK_EQ(injectSel, 'h');
}

static void test_inject_brake_bit()
{
  resetAll();
  runIn(3, 0, 0, 0);
  injectSel = INJECT_BRAKE_BIT;
  stepIn(0, 0, 0);
  CHECK_EQ(faultMask & F_COMPLEMENT, F_COMPLEMENT);
  CHECK_EQ(injectSel, 0);
}

static void test_inject_hang()
{
  resetAll();
  runIn(3, 0, 0, 0);
  injectSel = INJECT_HANG;
  fakeDelayHook = advanceTimer3;
  stepIn(0, 0, 0);
  CHECK_EQ(fakeDelayMs, HANG_MS);
  CHECK_EQ(injectSel, 0);
  CHECK_EQ(faultMask, F_WATCHDOG);
  CHECK_EQ(lampOut(), 1);
  stepIn(0, 0, 0);
  CHECK_EQ(fakeDelayMs, HANG_MS);
  CHECK_EQ(faultMask, F_WATCHDOG);
}

static void test_inject_invert()
{
  resetAll();
  runIn(3, 0, 0, 0);
  injectSel = INJECT_INVERT;
  runIn(MISMATCH_LIMIT_MS / CONTROL_PERIOD_MS + 1, 0, 0, 0);
  CHECK((faultMask & F_MONITOR) != 0);
  CHECK_EQ(faultMask & ~F_MONITOR, 0);
}

static void test_inject_drop_rx()
{
  resetAll();
  runIn(3, 0, 0, 0);
  injectSel = INJECT_DROP_RX;
  runIn(RX_TIMEOUT_MS / CONTROL_PERIOD_MS + 2, 0, 0, 0);
  CHECK_EQ(faultMask, F_TIMEOUT);
}

// ---------------------------------------------------------------------------
// Replay of the model-generated test vectors against an independent oracle of the requirements table

static int sldvChecks;
static int sldvMismatches;

#define SLDV_CHECK(c) do { sldvChecks++; if (!(c)) { sldvMismatches++; \
  failf("%d: case %d cycle %ld: %s", __LINE__, caseNo, (long)cycle, #c); } } while (0)

static void replayCase(int caseNo, const CAN_Data (*rows)[3], size_t nRows)
{
  resetAll();
  bool prevFault = false;
  int flashIdx = -1;
  long cycles = 0;
  sldvChecks = 0;
  sldvMismatches = 0;

  for (size_t r = 0; r < nRows; r++) {
    uint8_t t = 0, b = 0, p = 0;
    for (int j = 0; j < 3; j++) {
      uint8_t v = (uint8_t)(int)rows[r][j].data;
      if (rows[r][j].msgType == CAN_MsgType::throttle) t = v;
      if (rows[r][j].msgType == CAN_MsgType::brake_pedal) b = v;
      if (rows[r][j].msgType == CAN_MsgType::one_pedal) p = v;
    }
    long holdMs = TEST_HOLD_MS;
    if (r + 1 < nRows) holdMs = (long)((rows[r + 1][0].time - rows[r][0].time) * 1000.0f + 0.5f);
    long holdCycles = holdMs / CONTROL_PERIOD_MS;
    if (holdCycles < 1) holdCycles = 1;

    for (long c = 0; c < holdCycles; c++) {
      stepIn(t, b, p);
      cycles++;

      bool valid = b <= 100 && t <= 100 && p <= 1;
      bool hazardOn = false;
      bool faultExp = prevFault || !valid;
      bool flashing = faultExp || hazardOn;
      flashIdx = flashing ? flashIdx + 1 : -1;
      bool normal = valid && !prevFault && !hazardOn;
      bool mode = p == 1 && t < 30;
      bool fault = faultMask != 0;
      bool lamp = lampOut() != 0;

      if (b > 100) SLDV_CHECK(fault);
      if (t > 100) SLDV_CHECK(fault);
      if (p > 1) SLDV_CHECK(fault);
      if (prevFault) SLDV_CHECK(fault);
      if (valid && !prevFault) SLDV_CHECK(!fault);
      if (normal && b > 0) SLDV_CHECK(lamp);
      if (normal && b == 0 && mode) SLDV_CHECK(lamp);
      if (normal && b == 0 && !mode) SLDV_CHECK(!lamp);
      SLDV_CHECK((onePedalSlowing != 0) == mode);
      if (flashing) SLDV_CHECK(lamp == (bool)flashPattern(flashIdx));
      SLDV_CHECK((faultMask & ~(F_BRAKE_RANGE | F_THROTTLE_RANGE | F_ONEPEDAL_RANGE | F_TIMEOUT)) == 0);

      prevFault = faultExp;
    }
  }
  printf("      SLDV case %02d: rows=%u cycles=%ld checks=%d mismatches=%d\n",
         caseNo, (unsigned)nRows, cycles, sldvChecks, sldvMismatches);
}

#define SLDV_TEST(id, n) static void sldv_##id() { replayCase(n, data_Test_case_##id, NUM_ROWS(data_Test_case_##id)); }
SLDV_TEST(01, 1)
SLDV_TEST(02, 2)
SLDV_TEST(03, 3)
SLDV_TEST(04, 4)
SLDV_TEST(05, 5)
SLDV_TEST(06, 6)
SLDV_TEST(07, 7)
SLDV_TEST(08, 8)
SLDV_TEST(09, 9)
SLDV_TEST(10, 10)
SLDV_TEST(11, 11)
SLDV_TEST(12, 12)

// ---------------------------------------------------------------------------

struct TestEntry { const char *name; const char *req; void (*fn)(); };

#define T(fn, req) {#fn, req, fn}
static const TestEntry kHostTests[] = {
  T(test_brake_boundary, "SYSR1/SYSR7"),
  T(test_throttle_one_pedal_boundary, "SYSR2/SYSR13"),
  T(test_throttle_range_boundary, "SYSR17"),
  T(test_one_pedal_range_boundary, "SYSR18/SYSR4"),
  T(test_negative_values_wrap, "SYSR7/17/18"),
  T(test_multiple_range_faults, "SYSR7/17/18"),
  T(test_invalid_frame_does_not_refresh, "SYSR5/SYSR7"),
  T(test_lamp_truth_table, "SYSR1/2/4/13"),
  T(test_steady_state_no_fault, "SYSR4"),
  T(test_latest_frame_wins_and_rx_bound, "SYSR3"),
  T(test_ignored_frames, "SYSR5"),
  T(test_fault_latched_forever, "SYSR11"),
  T(test_flash_timing, "SYSR10"),
  T(test_hazard_basic, "SYSR21/22"),
  T(test_hazard_off_resumes_normal, "SYSR22"),
  T(test_hazard_invalid_value_flashes, "SYSR21"),
  T(test_hazard_frame_ids, "SYSR21"),
  T(test_fault_during_hazard_keeps_phase, "SYSR10/21"),
  T(test_timeout_after_traffic, "SYSR5"),
  T(test_timeout_never_received, "SYSR5"),
  T(test_timeout_short_frames_do_not_refresh, "SYSR5"),
  T(test_timeout_other_ids_do_not_refresh, "SYSR5"),
  T(test_complement_corruption, "SYSR6/19"),
  T(test_monitor_mismatch_limit, "SYSR8/20"),
  T(test_monitor_mismatch_resets_on_match, "SYSR8/20"),
  T(test_monitor_mode_transitions, "SYSR8/20"),
  T(test_monitor_fault_to_flash_transition_no_false_alarm, "SYSR8/20"),
  T(test_monitor_flash_stuck_pin, "SYSR8/20"),
  T(test_watchdog_timer_setup, "SYSR9"),
  T(test_watchdog_no_false_alarm, "SYSR9"),
  T(test_watchdog_just_under_limit, "SYSR9"),
  T(test_watchdog_control_stops_timer1_running, "SYSR9"),
  T(test_watchdog_common_cause_timer1_stopped, "SYSR9"),
  T(test_watchdog_after_trip, "SYSR9"),
  T(test_watchdog_isr_vector, "SYSR9"),
  T(test_isr_glue_and_timer_setup, "SYSR3"),
  T(test_display_on_fault, "SYSR12"),
  T(test_display_on_watchdog_fault, "SYSR12"),
  T(test_display_from_monitor_fault_within_two_cycles, "SYSR12"),
  T(test_display_resend_period, "SYSR12"),
  T(test_display_retry_on_send_failure, "SYSR12"),
  T(test_failsafe_sends_with_control_dead, "SYSR12/SYSR9"),
  T(test_failsafe_skips_when_bus_held, "SYSR12"),
  T(test_failsafe_silent_without_fault, "SYSR12"),
  T(test_mutex_balanced, "design"),
  T(test_exec_time_recorded, "design"),
  T(test_setup_configuration, "design"),
  T(test_log_line, "design"),
  T(test_inject_commands_parsed, "fault injection"),
  T(test_inject_brake_bit, "fault injection"),
  T(test_inject_hang, "fault injection"),
  T(test_inject_invert, "fault injection"),
  T(test_inject_drop_rx, "fault injection"),
  T(sldv_01, "SLDV R1-R11"), T(sldv_02, "SLDV R1-R11"), T(sldv_03, "SLDV R1-R11"),
  T(sldv_04, "SLDV R1-R11"), T(sldv_05, "SLDV R1-R11"), T(sldv_06, "SLDV R1-R11"),
  T(sldv_07, "SLDV R1-R11"), T(sldv_08, "SLDV R1-R11"), T(sldv_09, "SLDV R1-R11"),
  T(sldv_10, "SLDV R1-R11"), T(sldv_11, "SLDV R1-R11"), T(sldv_12, "SLDV R1-R11"),
};

int main()
{
  int pass = 0, fail = 0;
  for (const TestEntry &t : kHostTests) {
    failLog.clear();
    failCount = 0;
    t.fn();
    if (failCount == 0) {
      printf("PASS %s [%s]\n", t.name, t.req);
      pass++;
    } else {
      printf("FAIL %s [%s]\n%s", t.name, t.req, failLog.c_str());
      fail++;
    }
  }
  printf("CHECKS %d\n", checkCount);
  printf("TOTAL %d PASS %d FAIL %d\n", pass + fail, pass, fail);
  return fail == 0 ? 0 : 1;
}
