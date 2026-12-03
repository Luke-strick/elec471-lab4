#!/bin/bash
# Fault-seeding run: apply single-point mutations to the sketch files and check that the host tests notice.
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC_DIR="$HERE/../arduino/lab4"
SCRATCH="${SCRATCH:-/home/luke/.claude/jobs/4737f09a/tmp/seed}"

# name | file | sed expression
MUTATIONS=(
  "brake range check > becomes >=|control.cpp|s/if (b > PCT_MAX)/if (b >= PCT_MAX)/"
  "one-pedal throttle threshold < becomes <=|control.cpp|s/(onePedal.v == 1 \&\& throttle.v < ONE_PEDAL_THROTTLE_PCT)/(onePedal.v == 1 \&\& throttle.v <= ONE_PEDAL_THROTTLE_PCT)/"
  "complement check removed|control.cpp|s/setFault(F_COMPLEMENT);/(void)0;/"
  "flash toggle count off by one|lab4.h|s/++f.count >= halfPeriod/++f.count > halfPeriod/"
  "rx timeout > becomes >=|control.cpp|s/> RX_TIMEOUT_MS)/>= RX_TIMEOUT_MS)/"
  "control task kicks Timer3 after the watchdog fired|hw_timers.cpp|:a;N;\$!ba;s/if (!(faultMask \& F_WATCHDOG))\n  {\n    TCNT3 = 0;/if (1)\n  {\n    TCNT3 = 0;/"
  "monitor mismatch limit > becomes >=|monitor.cpp|s/monMismatch \* CONTROL_PERIOD_MS > MISMATCH_LIMIT_MS/monMismatch * CONTROL_PERIOD_MS >= MISMATCH_LIMIT_MS/"
  "flashing starts with lamp off|lab4.h|s/^    f.lamp = true;/    f.lamp = false;/"
  "fault latch cleared by a valid frame|control.cpp|:a;N;\$!ba;s/\n    if (valid)\n    {\n/\n    if (valid)\n    {\n      faultMask = 0;\n/"
  "hazard ignored by control|control.cpp|s/bool flashing = faultMask != 0 || hazard.v != 0;/bool flashing = faultMask != 0;/"
  "display sent on wrong id|config.h|s/#define CAN_ID_DISPLAY 0x101/#define CAN_ID_DISPLAY 0x102/"
  "watchdogExpired does not drive the lamp|hw_timers.cpp|s/^  writeLamp(flasherStep(isrFlasher, WATCHDOG_FLASH_EXPIRIES));/  flasherStep(isrFlasher, WATCHDOG_FLASH_EXPIRIES);/"
)

rm -rf "$SCRATCH"
mkdir -p "$SCRATCH"

killed=0
total=0
rows=""
for entry in "${MUTATIONS[@]}"; do
  name="${entry%%|*}"
  rest="${entry#*|}"
  file="${rest%%|*}"
  expr="${rest#*|}"
  total=$((total + 1))
  dir="$SCRATCH/m$total"
  mkdir -p "$dir/arduino" "$dir/test"
  cp -r "$SRC_DIR" "$dir/arduino/lab4"
  cp -r "$HERE/stubs" "$HERE/test_lab4.cpp" "$dir/test/"
  sed -i "$expr" "$dir/arduino/lab4/$file"
  if cmp -s "$SRC_DIR/$file" "$dir/arduino/lab4/$file"; then
    echo "ERROR: mutation $total did not change the file: $name" >&2
    exit 2
  fi
  if ! g++ -std=c++17 -Wall -I "$dir/test/stubs" -o "$dir/test/t" "$dir/test/test_lab4.cpp" 2> "$dir/build.log"; then
    echo "ERROR: mutant $total does not compile: $name (see $dir/build.log)" >&2
    exit 2
  fi
  if "$dir/test/t" > "$dir/run.log" 2>&1; then
    verdict="SURVIVED"
  else
    verdict="KILLED"
    killed=$((killed + 1))
  fi
  failing=$(grep -c "^FAIL" "$dir/run.log")
  rows+=$(printf "%2d  %-9s %2d failing tests  %s" "$total" "$verdict" "$failing" "$name")$'\n'
done

echo "ID  RESULT    DETECTED BY        MUTATION"
printf "%s" "$rows"
echo "KILLED $killed of $total"
