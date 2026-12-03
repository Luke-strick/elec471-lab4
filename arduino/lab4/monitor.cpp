#include "lab4.h"

// Monitor task state.
static bool monFlashing;
static bool monLastPin;
static uint32_t monLastChange;
static uint8_t monMismatch;
volatile uint32_t monMaxUs;

// One monitor cycle: recompute the lamp from the complement copies and compare with the pin.
void monitorStep()
{
  uint32_t startUs = micros();
  uint32_t now = readCycle();

  taskENTER_CRITICAL();
  uint8_t mask = faultMask;
  uint8_t thr = checkedCopy(throttle);
  uint8_t brk = checkedCopy(brake);
  uint8_t pedal = checkedCopy(onePedal);
  uint8_t haz = checkedCopy(hazard);
  taskEXIT_CRITICAL();

  bool pin = digitalRead(LAMP_PIN) != LOW;
  if (pin != monLastPin)
  {
    monLastPin = pin;
    monLastChange = now;
  }

  // The Timer3 interrupt drives the lamp after a watchdog fault; nothing left to compare.
  if (!(mask & F_WATCHDOG))
  {
    bool flashing = mask != 0 || haz != 0;
    if (flashing != monFlashing)
    {
      monFlashing = flashing;
      monLastChange = now;
      monMismatch = 0;
    }

    if (flashing)
    {
      if ((now - monLastChange) * CONTROL_PERIOD_MS > FLASH_HALF_PERIOD_MS + MISMATCH_LIMIT_MS)
      {
        setFault(F_MONITOR);
      }
    }
    else
    {
      bool required = brk > 0 || (pedal == 1 && thr < ONE_PEDAL_THROTTLE_PCT);
      if (pin != required)
      {
        monMismatch++;
        if (monMismatch * CONTROL_PERIOD_MS > MISMATCH_LIMIT_MS)
        {
          setFault(F_MONITOR);
        }
      }
      else
      {
        monMismatch = 0;
      }
    }
  }

  recordMax(&monMaxUs, startUs);
}

// Caller holds the critical section.
void monitorReset(uint32_t now)
{
  monFlashing = false;
  monLastPin = false;
  monLastChange = now;
  monMismatch = 0;
}
