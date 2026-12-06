#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>
#
# Build, test, sanitize, format, analyze, and cross-compile runner for Hephaestus.

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
cd "${ROOT_DIR}"

usage() {
    cat <<'EOF'
Usage: ./tools/build.sh [command]

Commands:
  all (default)   Run static checks, python-tests, host-debug, host-release, host-sanitizers, host-tsan, host-clang, and ARM cross builds
  debug           Configure, build, and test host-debug preset
  release         Configure, build, and test host-release preset
  sanitizers      Configure, build, and test host-sanitizers preset (ASan + UBSan)
  tsan            Configure, build, and test host-tsan preset (ThreadSanitizer)
  clang           Configure, build, and test host-clang preset (Clang++)
  arm             Cross-compile all 4 SoCs (Debug + MinSizeRel), verify no-alloc, report footprint
  consume         Install host/cross package and verify examples/consume_package
  python-tests    Run Python unit tests for repository tooling
  format          Verify clang-format and static hygiene (no relative includes or (void) casts)
  format-fix      Format project C++ sources in place with clang-format
  tidy            Run clang-tidy across host-compiled production sources
  clean           Remove build/ and dist/ directories
  -h, --help      Show this help message
EOF
}

run_in_nix() {
    if command -v nix >/dev/null 2>&1 && [[ -z "${IN_NIX_SHELL:-}" ]]; then
        nix develop --command bash -euo pipefail -c "$1"
    else
        bash -euo pipefail -c "$1"
    fi
}

cmd_format() {
    echo "=== [build] Checking clang-format and static hygiene ==="
    run_in_nix '
        DIRS="include src tests"
        for d in examples hw_tests; do [ -d "$d" ] && DIRS="$DIRS $d"; done
        find $DIRS -type f \( -name "*.hpp" -o -name "*.cpp" \) -exec clang-format --dry-run --Werror {} +
    '
    if grep -rn '#include.*\.\.' include/ src/ tests/ examples/ 2>/dev/null; then
        echo "Error: relative #include '..' detected." >&2
        exit 1
    fi
    if grep -rnE '(^|[^[:alnum:]_])\(void\)[[:space:]]*' include/ src/ 2>/dev/null; then
        echo "Error: silenced (void) cast detected in library sources." >&2
        exit 1
    fi
    echo "[build] Static hygiene passed."
}

cmd_format_fix() {
    echo "=== [build] Formatting C++ sources in place ==="
    run_in_nix '
        DIRS="include src tests"
        for d in examples hw_tests; do [ -d "$d" ] && DIRS="$DIRS $d"; done
        find $DIRS -type f \( -name "*.hpp" -o -name "*.cpp" \) -exec clang-format -i {} +
    '
    echo "[build] Formatting complete."
}

cmd_python_tests() {
    echo "=== [build] Python tooling tests ==="
    python3 -m unittest discover -s tools -p 'test_*.py' -v
    python3 tools/fetch_specs.py --verify
}

cmd_preset() {
    local preset="$1"
    echo "=== [build] ${preset} ==="
    run_in_nix "
        cmake --preset ${preset}
        cmake --build --preset ${preset} -j
        ctest --preset ${preset} --output-on-failure
    "
}

cmd_arm() {
    echo "=== [build] Cross-compiling all 4 SoCs (Debug + MinSizeRel) + no-alloc + footprint ==="
    run_in_nix '
        for soc in stm32f207 stm32f407 stm32h743 zynq7000; do
            for suffix in "" "-release"; do
                preset="cross-${soc}${suffix}"
                echo "--- preset: ${preset} ---"
                cmake --preset "${preset}"
                cmake --build --preset "${preset}" -j
                cmake --build --preset "${preset}" --target hephaestus_verify_no_alloc
                if [[ "${suffix}" == "-release" ]]; then
                    cmake --build --preset "${preset}" --target hephaestus_report_footprint
                fi
            done
        done
    '
}

cmd_consume() {
    echo "=== [build] Install + consume_package smoke (host + ARM cross) ==="
    run_in_nix '
        PREFIX_HOST="${PWD}/install/hephaestus-host"
        rm -rf "${PREFIX_HOST}" build/consume-host
        cmake --preset host-debug
        cmake --build --preset host-debug -j
        cmake --install build/host-debug --prefix "${PREFIX_HOST}"
        cmake -S examples/consume_package -B build/consume-host -DCMAKE_PREFIX_PATH="${PREFIX_HOST}"
        cmake --build build/consume-host
        ./build/consume-host/hephaestus_consume_smoke

        for soc in stm32f407 zynq7000; do
            preset="cross-${soc}-release"
            prefix="${PWD}/install/hephaestus-${soc}"
            rm -rf "${prefix}" "build/consume-${soc}"
            cmake --preset "${preset}"
            cmake --build --preset "${preset}" -j
            cmake --install "build/${preset}" --prefix "${prefix}"
            cmake -S examples/consume_package -B "build/consume-${soc}" \
                -G Ninja \
                -DCMAKE_TOOLCHAIN_FILE="${PWD}/cmake/toolchains/arm-none-eabi-gcc.cmake" \
                -DCMAKE_PREFIX_PATH="${prefix}"
            cmake --build "build/consume-${soc}"
        done
    '
}

cmd_tidy() {
    echo "=== [build] clang-tidy ==="
    run_in_nix '
        cmake --preset host-clang
        cmake --build --preset host-clang -j
        FILES="$(find include src/core src/drivers -type f \( -name "*.cpp" \) 2>/dev/null | sort || true)"
        if [[ -n "${FILES}" ]]; then
            EXTRA_ARGS=""
            while IFS= read -r inc; do
                EXTRA_ARGS="${EXTRA_ARGS} --extra-arg=-isystem${inc}"
            done < <(clang++ -E -x c++ - -v </dev/null 2>&1 | awk "/#include <\.\.\.> search starts here:/{flag=1;next}/End of search list/{flag=0}flag{print \$1}")
            clang-tidy -p build/host-clang ${EXTRA_ARGS} ${FILES}
        else
            echo "[build] No host-compiled production driver .cpp files yet."
        fi
    '
}

cmd_clean() {
    echo "=== [build] Cleaning build/ install/ dist/ ==="
    rm -rf build install dist
}

CMD="${1:-all}"
case "${CMD}" in
    all|ci)
        cmd_format
        cmd_python_tests
        cmd_preset host-debug
        cmd_preset host-release
        cmd_preset host-sanitizers
        cmd_preset host-tsan
        cmd_preset host-clang
        cmd_arm
        cmd_consume
        ;;
    debug)        cmd_preset host-debug ;;
    release)      cmd_preset host-release ;;
    sanitizers)   cmd_preset host-sanitizers ;;
    tsan)         cmd_preset host-tsan ;;
    clang)        cmd_preset host-clang ;;
    arm)          cmd_arm ;;
    consume)      cmd_consume ;;
    python-tests) cmd_python_tests ;;
    format)       cmd_format ;;
    format-fix)   cmd_format_fix ;;
    tidy)         cmd_tidy ;;
    clean)        cmd_clean ;;
    -h|--help)    usage ;;
    *)
        echo "Unknown command: ${CMD}" >&2
        usage >&2
        exit 1
        ;;
esac
