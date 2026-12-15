#!/bin/sh
# SPDX-License-Identifier: MIT
# Flags are space-separated lists. Split them with pathname expansion disabled.
# shellcheck disable=SC2086
set -efu
cd "$(dirname "$0")"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cc=${CC:-cc}
flags="${CFLAGS:--O2 -std=c11} -fno-fast-math -ffp-contract=off -UNDEBUG"
lp=-DVQF_EXACT_LP
inv=-DVQF_EXACT_INV
mean=-DVQF_EXACT_MEAN
all="$lp $inv $mean"

"$cc" --version | head -1
"$cc" $flags replay.c -o "$tmp/replay" -lm -ldl

baseline() {
    echo "Reference options: $*"
    "$cc" $flags "$@" -fPIC -shared driver.c -o "$tmp/ref.so" -lm
}

compare() {
    echo "Test options: $*"
    "$cc" $flags "$@" -fPIC -shared driver.c -o "$tmp/opt.so" -lm
    "$tmp/replay" "$tmp/ref.so" "$tmp/opt.so"
}

baseline
for opts in "$lp" "$inv" "$mean" "$lp $inv" "$lp $mean" "$inv $mean" "$all"; do
    compare $opts
done

for opts in "-DVQF_OUTPUT_OBSERVER -DVQF_OUTPUT_TAU_ACC=0.3f -DVQF_JOSEPH_COVARIANCE_UPDATE" \
            "-DVQF_BOUNDED_OSCILLATION_REST -DVQF_OSCILLATION_DWELL_S=90" \
            "-DVQF_SINGLE_PRECISION"; do
    baseline $opts
    compare $opts $all
done

"$cc" $flags $all stress.c -o "$tmp/stress" -lm
"$tmp/stress"
if "$cc" $flags $all -ffast-math -c ../../src/vqf.c -o "$tmp/unsafe.o" 2>"$tmp/errors"; then
    echo "Exact kernels accepted fast-math" >&2
    exit 1
fi
grep -q 'Exact kernels require' "$tmp/errors"
echo "PASS fast-math rejected"
