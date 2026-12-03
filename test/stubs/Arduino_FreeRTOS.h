// Host stand-in for the FreeRTOS API used by the sketch; every call is recorded or a no-op.
#pragma once
#include "Arduino.h"

typedef int BaseType_t;
typedef void *TaskHandle_t;
typedef void (*TaskFunction_t)(void *);
typedef uint16_t TickType_t;

#define pdTRUE 1
#define pdFALSE 0
#define portMAX_DELAY 0xFFFF
#define portTICK_PERIOD_MS 16

#define taskENTER_CRITICAL() do {} while (0)
#define taskEXIT_CRITICAL() do {} while (0)
#define taskYIELD() (fakeYields++)

struct FakeTask { const char *name; uint16_t stack; int prio; TaskFunction_t fn; };
inline std::vector<FakeTask> fakeTasks;
inline uint32_t fakeYields;
inline uint32_t fakeNotifies;
inline int fakeTakesLeft = -1;  // ulTaskNotifyTake calls allowed before FakeTaskExit; -1: unlimited
struct FakeTaskExit {};

inline BaseType_t xTaskCreate(TaskFunction_t fn, const char *name, uint16_t stack, void *, int prio, TaskHandle_t *h) {
  fakeTasks.push_back({name, stack, prio, fn});
  if (h) *h = (void *)(uintptr_t)fakeTasks.size();
  return pdTRUE;
}
inline void vTaskDelay(TickType_t) {}
inline uint32_t ulTaskNotifyTake(BaseType_t, TickType_t) {
  if (fakeTakesLeft == 0) throw FakeTaskExit();
  if (fakeTakesLeft > 0) fakeTakesLeft--;
  return 1;
}
inline std::vector<TaskHandle_t> fakeNotified;
inline void vTaskNotifyGiveFromISR(TaskHandle_t h, BaseType_t *woken) { fakeNotifies++; fakeNotified.push_back(h); *woken = pdTRUE; }
inline void xTaskNotifyGive(TaskHandle_t h) { fakeNotified.push_back(h); }
