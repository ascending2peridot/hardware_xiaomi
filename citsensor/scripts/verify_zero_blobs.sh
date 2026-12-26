#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Standalone zero-blob gate script for `als-cwb-daemon`: proves zero forbidden
# DT_NEEDED dependencies (including no citsensor AIDL stub, QSH, or OEM libs).
set -euo pipefail

DAEMON_ELF="${1:-}"

if [[ -z "$DAEMON_ELF" ]]; then
    echo "Usage: $0 <als-cwb-daemon_elf>" >&2
    exit 2
fi

READELF="$(command -v llvm-readelf || command -v readelf)"

FORBIDDEN=(
    "vendor.xiaomi.sensor.citsensorservice-V1-ndk.so"
    "libclient2slpi.notifier.so"
    "libqsh.so"
    "libsnsapi.so"
    "libsensorslog.so"
    "libqmi_cci.so"
    "libqmi_common_so.so"
    "libqmi_encdec.so"
    "libprotobuf-cpp-lite"
    "libjsoncpp.so"
    "libtinyxml2"
    "libmisight.so"
    "xiaomi.system.hypsys.common-V1-ndk.so"
)

echo "[1/1] Checking DT_NEEDED of standalone daemon: $DAEMON_ELF"
NEEDED="$($READELF -d "$DAEMON_ELF" | awk '/\(NEEDED\)/{print $NF}')"
FAIL=0
for lib in "${FORBIDDEN[@]}"; do
    if grep -q "$lib" <<<"$NEEDED"; then
        echo "  FAIL: forbidden DT_NEEDED found: $lib" >&2
        FAIL=1
    fi
done
[[ $FAIL -eq 0 ]] && echo "  PASS: zero forbidden DT_NEEDED libraries"

exit $FAIL
