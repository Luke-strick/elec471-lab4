// Host stand-in for FreeRTOS mutexes; counts takes and gives.
#pragma once
#include "Arduino_FreeRTOS.h"

typedef void *SemaphoreHandle_t;
inline int fakeMutexTakes;
inline int fakeMutexGives;
inline SemaphoreHandle_t xSemaphoreCreateMutex() { static int n; return (void *)(uintptr_t)(++n); }
inline bool fakeMutexTakeFails;  // true: xSemaphoreTake times out and does not count as a take
inline BaseType_t xSemaphoreTake(SemaphoreHandle_t, TickType_t) {
  if (fakeMutexTakeFails) return pdFALSE;
  fakeMutexTakes++;
  return pdTRUE;
}
inline BaseType_t xSemaphoreGive(SemaphoreHandle_t) { fakeMutexGives++; return pdTRUE; }
