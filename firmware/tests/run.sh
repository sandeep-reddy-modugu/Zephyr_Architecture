#!/bin/sh
# Tests core/ on the PC. Needs any C compiler.
set -e
cd "$(dirname "$0")/.."
cc -std=c11 -Wall -Wextra -Icore/include tests/test_core.c core/src/*.c -lm -o /tmp/test_core
/tmp/test_core
