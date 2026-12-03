#include "lab4.h"

#define LOG_COLS 9
#define LOG_COL_GAP 2
#define LOG_MIN_WIDTH 7

static const char *const kLogNames[LOG_COLS] = {
    "cycle", "throttle", "brake", "one_pedal", "hazard", "lamp", "fault_mask", "ctrl_max_us", "mon_max_us"};

// Logger state: fault bits already reported by logFaults().
static uint8_t faultsLogged;

#if FAULT_INJECTION
volatile uint8_t injectSel;
#endif

// Pads column col so that text of length used ends right-aligned under the column's name.
static void logPad(uint8_t col, uint8_t used)
{
  uint8_t width = strlen(kLogNames[col]);
  if (width < LOG_MIN_WIDTH)
  {
    width = LOG_MIN_WIDTH;
  }
  for (uint8_t i = used; i < width + LOG_COL_GAP; i++)
  {
    Serial.print(' ');
  }
}

// Prints v right-aligned under column col; a nonzero tag is printed first and counts toward the width.
static void logField(uint8_t col, uint32_t v, char tag = 0)
{
  uint8_t digits = 1;
  for (uint32_t t = v; t >= 10; t /= 10)
  {
    digits++;
  }
  if (tag)
  {
    Serial.print(tag);
    digits++;
  }
  logPad(col, digits);
  Serial.print(v);
}

void logHeader()
{
  for (uint8_t col = 0; col < LOG_COLS; col++)
  {
    logPad(col, strlen(kLogNames[col]));
    Serial.print(kLogNames[col]);
  }
  Serial.println();
}

void logHeaderLocked()
{
  xSemaphoreTake(xSerialMutex, portMAX_DELAY);
  logHeader();
  xSemaphoreGive(xSerialMutex);
}

// Prints one log row. A fault row is marked F and shows the most recent rejected
// 0x512 frame in the input columns; it prints only when new fault bits have latched.
static void logRow(bool faultRow)
{
  taskENTER_CRITICAL();
  uint8_t fresh = faultMask & ~faultsLogged;
  bool useRejected = faultRow && rejSeen;
  uint32_t c = cycle;
  uint32_t thr = useRejected ? rejThrottle : throttle.v;
  uint32_t brk = useRejected ? rejBrake : brake.v;
  uint32_t pedal = useRejected ? rejOnePedal : onePedal.v;
  uint32_t haz = hazard.v;
  uint32_t mask = faultMask;
  uint32_t cMax = ctrlMaxUs;
  uint32_t mMax = monMaxUs;
  if (faultRow)
  {
    faultsLogged |= fresh;
  }
  taskEXIT_CRITICAL();
  if (faultRow && !fresh)
  {
    return;
  }
  uint32_t lamp = digitalRead(LAMP_PIN) != LOW;

  xSemaphoreTake(xSerialMutex, portMAX_DELAY);
  logField(0, c, faultRow ? 'F' : 0);
  logField(1, thr);
  logField(2, brk);
  logField(3, pedal);
  logField(4, haz);
  logField(5, lamp);
  logField(6, mask);
  logField(7, cMax);
  logField(8, mMax);
  Serial.println();
  xSemaphoreGive(xSerialMutex);
}

void logLine()
{
  logRow(false);
}

void logFaults()
{
  logRow(true);
}

// Caller holds the critical section.
void logReset()
{
  faultsLogged = 0;
#if FAULT_INJECTION
  injectSel = 0;
#endif
}

#if FAULT_INJECTION
void pollInjectCommands()
{
  while (Serial.available() > 0)
  {
    int c = Serial.read();
    if (c == INJECT_BRAKE_BIT || c == INJECT_HANG || c == INJECT_INVERT || c == INJECT_DROP_RX)
    {
      injectSel = (uint8_t)c;
      xSemaphoreTake(xSerialMutex, portMAX_DELAY);
      Serial.print(F("INJECT "));
      Serial.println((char)c);
      xSemaphoreGive(xSerialMutex);
    }
  }
}
#endif
