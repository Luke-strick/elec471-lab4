#include "lab4.h"

static const byte kFailText[DISPLAY_LEN] = {'B', 'R', 'K', ' ', 'F', 'A', 'I', 'L'};

Checked throttle = {0, INV(0)};
Checked brake = {0, INV(0)};
Checked onePedal = {0, INV(0)};
Checked hazard = {0, INV(0)};
volatile uint8_t onePedalSlowing;

volatile uint8_t rejThrottle;
volatile uint8_t rejBrake;
volatile uint8_t rejOnePedal;
volatile bool rejSeen;

// Control task state.
static uint32_t lastRxCycle;
static Flasher ctrlFlasher;
static bool displaySent;
static uint32_t lastDisplayCycle;
volatile uint32_t ctrlMaxUs;

static void handleFrame(unsigned long id, byte len, const byte *buf, uint32_t now)
{
  if (id == CAN_ID_INPUTS)
  {
    if (len < INPUTS_MIN_LEN)
    {
      return;
    }
    uint8_t t = buf[IDX_THROTTLE];
    uint8_t b = buf[IDX_BRAKE];
    uint8_t p = buf[IDX_ONE_PEDAL];
    // Follows the latest received values whether or not they are in range.
    onePedalSlowing = (p == 1 && t < ONE_PEDAL_THROTTLE_PCT);
    bool valid = true;
    if (b > PCT_MAX)
    {
      setFault(F_BRAKE_RANGE);
      valid = false;
    }
    if (t > PCT_MAX)
    {
      setFault(F_THROTTLE_RANGE);
      valid = false;
    }
    if (p > ONE_PEDAL_MAX)
    {
      setFault(F_ONEPEDAL_RANGE);
      valid = false;
    }
    if (valid)
    {
      taskENTER_CRITICAL();
      checkedSet(throttle, t);
      checkedSet(brake, b);
      checkedSet(onePedal, p);
      taskEXIT_CRITICAL();
      lastRxCycle = now;
    }
    else
    {
      taskENTER_CRITICAL();
      rejThrottle = t;
      rejBrake = b;
      rejOnePedal = p;
      rejSeen = true;
      taskEXIT_CRITICAL();
    }
  }
  else if ((id == CAN_ID_HAZARD_ITEM && len == 1) || (id == CAN_ID_HAZARD_DBC && len >= 1))
  {
    uint8_t h = buf[0];
    taskENTER_CRITICAL();
    checkedSet(hazard, h);
    taskEXIT_CRITICAL();
  }
}

static void receiveFrames(uint32_t now)
{
  for (uint8_t i = 0; i < CAN_RX_MAX_PER_CYCLE; i++)
  {
    unsigned long id;
    byte len;
    byte buf[CAN_MAX_CHAR_IN_MESSAGE];
    if (CAN.readMsgBufID(&id, &len, buf) != CAN_OK)
    {
      break;
    }
#if FAULT_INJECTION
    if (injectSel == INJECT_DROP_RX)
    {
      continue;
    }
#endif
    handleFrame(id, len, buf, now);
  }
}

static void sendFailText(uint32_t now)
{
  byte r1 = CAN.sendMsgBuf(CAN_ID_DISPLAY, 0, 0, DISPLAY_LEN, kFailText, false);
  byte r2 = CAN.sendMsgBuf(CAN_ID_DASH, 0, 0, DISPLAY_LEN, kFailText, false);
  if (r1 == CAN_OK && r2 == CAN_OK)
  {
    displaySent = true;
    lastDisplayCycle = now;
  }
}

// One control cycle.
void controlStep()
{
  uint32_t startUs = micros();
  uint32_t now = readCycle();

#if FAULT_INJECTION
  if (injectSel == INJECT_HANG)
  {
    injectSel = 0;
    delay(HANG_MS);
  }
#endif

  xSemaphoreTake(xCanMutex, portMAX_DELAY);

  receiveFrames(now);

  if ((now - lastRxCycle) * CONTROL_PERIOD_MS > RX_TIMEOUT_MS)
  {
    setFault(F_TIMEOUT);
  }

#if FAULT_INJECTION
  if (injectSel == INJECT_BRAKE_BIT)
  {
    injectSel = 0;
    brake.v = brake.v ^ 1;
  }
#endif

  if (!checkedOk(throttle) || !checkedOk(brake) || !checkedOk(onePedal) || !checkedOk(hazard))
  {
    setFault(F_COMPLEMENT);
  }

  bool flashing = faultMask != 0 || hazard.v != 0;
  bool lamp;
  if (flashing)
  {
    lamp = flasherStep(ctrlFlasher, FLASH_HALF_PERIOD_CYCLES);
  }
  else
  {
    ctrlFlasher.active = false;
    lamp = brake.v > 0 || (onePedal.v == 1 && throttle.v < ONE_PEDAL_THROTTLE_PCT);
  }

#if FAULT_INJECTION
  if (injectSel == INJECT_INVERT)
  {
    lamp = !lamp;
  }
#endif

  // The Timer3 interrupt owns the lamp once the watchdog has fired.
  taskENTER_CRITICAL();
  if (!(faultMask & F_WATCHDOG))
  {
    writeLamp(lamp);
  }
  taskEXIT_CRITICAL();

  if (faultMask != 0 &&
      (!displaySent || (now - lastDisplayCycle) * CONTROL_PERIOD_MS >= DISPLAY_RESEND_MS))
  {
    sendFailText(now);
  }

  xSemaphoreGive(xCanMutex);

  // Restarting Timer3 marks the cycle complete. After the watchdog has fired it keeps
  // running so its interrupt keeps flashing the lamp.
  taskENTER_CRITICAL();
  if (!(faultMask & F_WATCHDOG))
  {
    TCNT3 = 0;
  }
  taskEXIT_CRITICAL();
  recordMax(&ctrlMaxUs, startUs);
}

// Caller holds the critical section.
void controlReset(uint32_t now)
{
  checkedSet(throttle, 0);
  checkedSet(brake, 0);
  checkedSet(onePedal, 0);
  checkedSet(hazard, 0);
  onePedalSlowing = 0;
  lastRxCycle = now;
  ctrlFlasher.active = false;
  displaySent = false;
  rejSeen = false;
}
