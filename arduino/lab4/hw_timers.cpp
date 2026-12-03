#include "lab4.h"

volatile uint32_t cycle;

// Timer3 watchdog interrupt state.
static Flasher isrFlasher;

// Body of the Timer1 interrupt; runs with interrupts disabled.
void timerTick()
{
  cycle++;
}

// Wakes only the control task, which releases the fail-safe and monitor tasks. Arduino_FreeRTOS's
// xTaskResumeAll, built with configUSE_MINI_LIST_ITEM under strict aliasing, mishandles
// more than one task in xPendingReadyList and hangs with interrupts disabled.
ISR(TIMER1_COMPA_vect)
{
  timerTick();
  BaseType_t woken = pdFALSE;
  vTaskNotifyGiveFromISR(hControl, &woken);
  if (woken)
  {
    taskYIELD();
  }
}

// Body of the Timer3 interrupt; runs every WATCHDOG_LIMIT_MS until the control task
// restarts the countdown, which it never does once F_WATCHDOG is set.
void watchdogExpired()
{
  faultMask |= F_WATCHDOG;
  writeLamp(flasherStep(isrFlasher, WATCHDOG_FLASH_EXPIRIES));
}

ISR(TIMER3_COMPA_vect)
{
  watchdogExpired();
}

void startTimer1()
{
  noInterrupts();
  TCCR1A = 0;
  TCCR1B = _BV(WGM12) | _BV(CS11) | _BV(CS10); // CTC, prescaler TIMER1_PRESCALER
  OCR1A = TIMER1_OCR;
  TCNT1 = 0;
  TIFR1 = _BV(OCF1A); // clear the compare flag left by the core's PWM setup
  TIMSK1 = _BV(OCIE1A);
  interrupts();
}

void startTimer3()
{
  noInterrupts();
  TCCR3A = 0;
  TCCR3B = _BV(WGM32) | _BV(CS31) | _BV(CS30); // CTC, prescaler TIMER3_PRESCALER
  OCR3A = TIMER3_OCR;
  TCNT3 = 0;
  TIFR3 = _BV(OCF3A);
  TIMSK3 = _BV(OCIE3A);
  interrupts();
}

void watchdogReset()
{
  TCNT3 = 0;
  isrFlasher.active = false;
}

// Writes the lamp unless the Timer3 interrupt owns it. The check and the write share one
// critical section, so the task and the interrupt never both drive the pin.
void lampCommand(bool on)
{
  taskENTER_CRITICAL();
  if (!(faultMask & F_WATCHDOG))
  {
    writeLamp(on);
  }
  taskEXIT_CRITICAL();
}

// Restarting Timer3 marks the cycle complete. After the watchdog has fired it keeps
// running so its interrupt keeps flashing the lamp.
void watchdogKick()
{
  taskENTER_CRITICAL();
  if (!(faultMask & F_WATCHDOG))
  {
    TCNT3 = 0;
  }
  taskEXIT_CRITICAL();
}
