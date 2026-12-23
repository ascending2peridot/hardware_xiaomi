#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# F0 / F5 gate script: proves zero citsensor blobs and zero forbidden DT_NEEDED
# dependencies, and validates ABI compatibility of the clean-room -V1-ndk.so.
set -euo pipefail

DAEMON_ELF="${1:-}"
STUB_ELF="${2:-}"
NOTIFIER_ELF="${3:-}"

if [[ -z "$DAEMON_ELF" || -z "$STUB_ELF" ]]; then
    echo "Usage: $0 <daemon_elf> <cleanroom_v1_ndk_so> [libclient2slpi.notifier.so]" >&2
    exit 2
fi

READELF="$(command -v llvm-readelf || command -v readelf)"

FORBIDDEN=(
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

echo "[1/3] Checking DT_NEEDED of daemon: $DAEMON_ELF"
NEEDED="$($READELF -d "$DAEMON_ELF" | awk '/\(NEEDED\)/{print $NF}')"
FAIL=0
for lib in "${FORBIDDEN[@]}"; do
    if grep -q "$lib" <<<"$NEEDED"; then
        echo "  FAIL: forbidden DT_NEEDED found: $lib" >&2
        FAIL=1
    fi
done
[[ $FAIL -eq 0 ]] && echo "  PASS: zero forbidden DT_NEEDED libraries"

echo "[2/3] Checking SONAME and required ABI symbols of clean-room stub: $STUB_ELF"
SONAME="$($READELF -d "$STUB_ELF" | awk '/\(SONAME\)/{print $NF}')"
if [[ "$SONAME" != "[vendor.xiaomi.sensor.citsensorservice-V1-ndk.so]" ]]; then
    echo "  FAIL: unexpected SONAME: $SONAME" >&2
    FAIL=1
fi

SYMS="$($READELF -Ws --dyn-syms "$STUB_ELF")"
REQUIRED_SYMS=(
    "_ZN4aidl6vendor6xiaomi6sensor16citsensorservice17ICitSensorService10descriptorE"
    "_ZN4aidl6vendor6xiaomi6sensor16citsensorservice17ICitSensorService10fromBinderERKN3ndk10SpAIBinderE"
    "_ZN4aidl6vendor6xiaomi6sensor16citsensorservice18BpCitSensorService14initHallSocketEbPi"
    "_ZN4aidl6vendor6xiaomi6sensor16citsensorservice18BpCitSensorService12getHallEventEPi"
    "_ZN4aidl6vendor6xiaomi6sensor16citsensorservice18BpCitSensorService9calibrateEiiPi"
    "_ZN4aidl6vendor6xiaomi6sensor16citsensorservice18BpCitSensorService16channelCalibrateEiifPi"
    "_ZN4aidl6vendor6xiaomi6sensor16citsensorservice18BpCitSensorService9getConfigEiPNSt3__16vectorIfNS5_9allocatorIfEEEEiiPi"
    "_ZN4aidl6vendor6xiaomi6sensor16citsensorservice18BpCitSensorService9setConfigEiifPi"
    "_ZN4aidl6vendor6xiaomi6sensor16citsensorservice18BpCitSensorService8selftestEiiPi"
    "_ZN4aidl6vendor6xiaomi6sensor16citsensorservice18BpCitSensorService11collectDataEiPi"
    "_ZN4aidl6vendor6xiaomi6sensor16citsensorservice18BpCitSensorService14triggerCwbDumpEiibPi"
    "_ZN4aidl6vendor6xiaomi6sensor16citsensorservice18BpCitSensorService25enableCitSensorServiceLogEb"
    "_ZN4aidl6vendor6xiaomi6sensor16citsensorservice18BpCitSensorService13getCalibratedEPNSt3__112basic_stringIcNS5_11char_traitsIcEENS5_9allocatorIcEEEE"
    "_ZN4aidl6vendor6xiaomi6sensor16citsensorservice18BpCitSensorService13setBrightnessEiPi"
    "_ZN4aidl6vendor6xiaomi6sensor16citsensorservice18BpCitSensorService14setArrayConfigEiPNSt3__16vectorIfNS5_9allocatorIfEEEEiPi"
    "_ZN4aidl6vendor6xiaomi6sensor16citsensorservice18BpCitSensorService11getSensorSnEiPNSt3__16vectorIDsNS5_9allocatorIDsEEEEPi"
    "_ZN4aidl6vendor6xiaomi6sensor16citsensorservice18BpCitSensorService10getRegDataEiPi"
    "_ZN4aidl6vendor6xiaomi6sensor16citsensorservice18BpCitSensorService8misCheckEv"
)
for s in "${REQUIRED_SYMS[@]}"; do
    if ! grep -q "$s" <<<"$SYMS"; then
        echo "  FAIL: missing required ABI symbol in stub: $s" >&2
        FAIL=1
    fi
done
[[ $FAIL -eq 0 ]] && echo "  PASS: SONAME and all 18 required ABI symbols present"

if [[ -n "$NOTIFIER_ELF" ]]; then
    echo "[3/3] Checking unresolved citsensorservice imports of notifier: $NOTIFIER_ELF"
    NOTIF_UND="$($READELF -Ws --dyn-syms "$NOTIFIER_ELF" | awk '/UND/ && /citsensorservice/{print $NF}')"
    for u in $NOTIF_UND; do
        if ! grep -q "$u" <<<"$SYMS"; then
            echo "  FAIL: notifier UND symbol not provided by clean-room stub: $u" >&2
            FAIL=1
        fi
    done
    [[ $FAIL -eq 0 ]] && echo "  PASS: all notifier imports satisfied by clean-room stub"
fi

exit $FAIL
