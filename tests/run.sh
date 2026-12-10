#!/bin/sh
# Host tests for the non-blocking SCH16T driver: the real driver, HAL
# callback forwarding and bring-up test, compiled against a simulated
# SCH16T behind a fake HAL (tests/mock). No board needed.
# Usage, from the repo root or anywhere:  sh tests/run.sh
set -e
cd "$(dirname "$0")/.."
CC="${CC:-cc}"
SAN="${SAN:--fsanitize=address,undefined}"
"$CC" -std=c11 -Wall -Wextra -g $SAN -Itests/mock -ICore/Inc \
    tests/test_sch16t.c Core/Src/sch16t.c Core/Src/sch16t_hal_callbacks.c \
    Core/Src/sch16t_test.c -o tests/test_sch16t -lm
ASAN_OPTIONS="${ASAN_OPTIONS:-detect_stack_use_after_return=1}" ./tests/test_sch16t
