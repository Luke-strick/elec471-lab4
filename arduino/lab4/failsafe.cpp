#include "lab4.h"

static const byte kFailText[DISPLAY_LEN] = {'B', 'R', 'K', ' ', 'F', 'A', 'I', 'L'};

// Fail-safe task state.
static bool displaySent;
static uint32_t lastDisplayCycle;

// Marks the text as sent only when both frames were queued, so a failed send retries.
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

// One fail-safe pass: send the failure text while a fault is latched, again every
// DISPLAY_RESEND_MS. A dead Control task may hold xCanMutex mid-transfer; the send is
// skipped when the bus is not free within FAILSAFE_MUTEX_WAIT_TICKS.
void failSafeStep()
{
  if (faultMask == 0)
  {
    return;
  }

  uint32_t now = readCycle();
  if (displaySent && (now - lastDisplayCycle) * CONTROL_PERIOD_MS < DISPLAY_RESEND_MS)
  {
    return;
  }

  if (xSemaphoreTake(xCanMutex, FAILSAFE_MUTEX_WAIT_TICKS) != pdTRUE)
  {
    return;
  }
  sendFailText(now);
  xSemaphoreGive(xCanMutex);
}

void failSafeReset()
{
  displaySent = false;
}
