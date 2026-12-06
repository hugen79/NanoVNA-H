#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
CC_BIN="${CC:-cc}"
CFLAGS=(-std=c11 -O2 -Wall -Wextra -Werror -Wundef -fsanitize=undefined -fno-sanitize-recover=all -I"$SCRIPT_DIR/stubs" -I"$REPO_ROOT" -I"$REPO_ROOT/NANOVNA_STM32_F072")

TMP_DIR="$(mktemp -d)"
cleanup() {
  rm -rf "$TMP_DIR"
}
trap cleanup EXIT

shopt -s nullglob
tests=("$SCRIPT_DIR"/test_*.c)
if [ "${#tests[@]}" -eq 0 ]; then
  echo "No host tests found in $SCRIPT_DIR" >&2
  exit 1
fi

passed=0
for src in "${tests[@]}"; do
  name="$(basename "$src" .c)"
  bin="$TMP_DIR/$name"
  echo "==> Building $name"
  "$CC_BIN" "${CFLAGS[@]}" "$src" -lm -o "$bin"
  echo "==> Running $name"
  "$bin"
  passed=$((passed + 1))
done

echo "All $passed host test suite(s) passed."
