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
  arm             Cross-compile all 5 SoCs (Debug + MinSizeRel), verify no-alloc, report footprint
  examples        Compile the user examples for every supported SoC. Does not flash
  emulate         Build and run the Renode/QEMU suites. Does not flash
  consume         Install host/cross package and verify examples/consume_package
  python-tests    Run Python unit tests for repository tooling
  format          Verify clang-format and static hygiene (no relative includes or (void) casts)
  format-fix      Format project C++ sources in place with clang-format
  tidy            Run clang-tidy across host-compiled production sources
  clean           Remove build/, install/, and dist/. Does not remove docs/evidence
  -h, --help      Show this help message

Nix is used only when the required compiler is not already on PATH.
Set HEPHAESTUS_JOBS to cap build parallelism (default: nproc).
EOF
}

jobs() {
    echo "${HEPHAESTUS_JOBS:-$(nproc)}"
}

have_host_tools() {
    command -v cmake >/dev/null 2>&1 && command -v g++ >/dev/null 2>&1 && command -v ninja >/dev/null 2>&1
}

have_arm_tools() {
    command -v arm-none-eabi-g++ >/dev/null 2>&1
}

run_with_tools() {
    local probe="$1"
    local script="$2"
    if [[ -n "${IN_NIX_SHELL:-}" ]] || "${probe}"; then
        bash -euo pipefail -c "${script}"
    elif command -v nix >/dev/null 2>&1; then
        nix develop --command bash -euo pipefail -c "${script}"
    else
        bash -euo pipefail -c "${script}"
    fi
}

run_host() {
    run_with_tools have_host_tools "$1"
}

run_arm() {
    run_with_tools have_arm_tools "$1"
}

run_nix() {
    if [[ -n "${IN_NIX_SHELL:-}" ]] || ! command -v nix >/dev/null 2>&1; then
        bash -euo pipefail -c "$1"
    else
        nix develop --command bash -euo pipefail -c "$1"
    fi
}

compiler_can_link() {
    local compiler="$1"
    local probe
    probe="$(mktemp)"
    if echo 'int main(){return 0;}' | "${compiler}" -x c++ - -o "${probe}" >/dev/null 2>&1; then
        rm -f "${probe}"
        return 0
    fi
    rm -f "${probe}"
    return 1
}

run_format() {
    # Prefer the Nix clang-format pinned by this repository. A newer system
    # clang-format reflows sources that the pinned formatter accepts.
    if [[ -n "${IN_NIX_SHELL:-}" ]]; then
        bash -euo pipefail -c "$1"
    elif command -v nix >/dev/null 2>&1; then
        nix develop --command bash -euo pipefail -c "$1"
    elif command -v clang-format >/dev/null 2>&1; then
        bash -euo pipefail -c "$1"
    else
        echo "Error: clang-format was not found." >&2
        exit 1
    fi
}

cmd_format() {
    echo "=== [build] Checking clang-format and static hygiene ==="
    run_format '
        DIRS="include src tests"
        for d in examples hw_tests; do [ -d "$d" ] && DIRS="$DIRS $d"; done
        find $DIRS -type f \( -name "*.hpp" -o -name "*.cpp" \) -exec clang-format --dry-run --Werror {} +
    '
    if grep -rn '#include.*\.\.' include/ src/ tests/ examples/ 2>/dev/null; then
        echo "Error: relative #include '..' detected." >&2
        exit 1
    fi
    if grep -rnE '(^|[^[:alnum:]_])\(void\)[[:space:]]*' include/ src/ examples/ 2>/dev/null; then
        echo "Error: silenced (void) cast detected in library sources." >&2
        exit 1
    fi
    echo "[build] Static hygiene passed."
}

cmd_format_fix() {
    echo "=== [build] Formatting C++ sources in place ==="
    run_format '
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
    local runner="run_host"
    local compiler="g++"
    case "${preset}" in
        host-clang|host-tsan) compiler="clang++" ;;
    esac
    if ! compiler_can_link "${compiler}"; then
        runner="run_nix"
    fi
    echo "=== [build] ${preset} ==="
    "${runner}" "
        compiler=\$(command -v ${compiler})
        stamp=\"build/${preset}/.hephaestus-compiler\"
        id=\"\${compiler} \$(\"\${compiler}\" --version | head -n 1)\"
        if [[ ! -f \"\${stamp}\" && -f \"build/${preset}/CMakeCache.txt\" ]]; then
            rm -rf \"build/${preset}\"
        elif [[ -f \"\${stamp}\" && \"\$(cat \"\${stamp}\")\" != \"\${id}\" ]]; then
            rm -rf \"build/${preset}\"
        fi
        mkdir -p \"build/${preset}\"
        printf '%s\n' \"\${id}\" > \"\${stamp}\"
        cmake --preset ${preset}
        cmake --build --preset ${preset} -j$(jobs)
        ctest --preset ${preset} --output-on-failure
    "
}

cmd_arm() {
    echo "=== [build] Cross-compiling all 5 SoCs (Debug + MinSizeRel) + no-alloc + footprint ==="
    run_arm "
        for soc in stm32f207 stm32f407 stm32f746 stm32h743 zynq7000; do
            for suffix in \"\" \"-release\"; do
                preset=\"cross-\${soc}\${suffix}\"
                echo \"--- preset: \${preset} ---\"
                cmake --preset \"\${preset}\"
                cmake --build --preset \"\${preset}\" -j$(jobs)
                cmake --build --preset \"\${preset}\" --target hephaestus_verify_no_alloc
                if [[ \"\${suffix}\" == \"-release\" ]]; then
                    cmake --build --preset \"\${preset}\" --target hephaestus_report_footprint
                fi
            done
        done
    "
}

cmd_examples() {
    echo "=== [build] Compiling user examples (no flash) ==="
    run_host "
        cmake --preset host-debug -DHEPHAESTUS_BUILD_EXAMPLES=ON
        cmake --build --preset host-debug -j$(jobs) --target hephaestus_example_custom_env
        ./build/host-debug/examples/hephaestus_example_custom_env
    "
    run_arm "
        for soc in stm32f207 stm32f407 stm32f746 stm32h743 zynq7000; do
            preset=\"cross-\${soc}\"
            echo \"--- examples: \${preset} ---\"
            cmake --preset \"\${preset}\" -DHEPHAESTUS_BUILD_EXAMPLES=ON
            cmake --build --preset \"\${preset}\" -j$(jobs)
        done
    "
}

cmd_emulate() {
    echo "=== [build] Renode and QEMU suites ==="
    python3 tools/run_emulation.py --build
}

cmd_consume() {
    echo "=== [build] Install + consume_package smoke (host + ARM cross) ==="
    run_host "
        PREFIX_HOST=\"\${PWD}/install/hephaestus-host\"
        rm -rf \"\${PREFIX_HOST}\" build/consume-host
        cmake --preset host-debug
        cmake --build --preset host-debug -j$(jobs)
        cmake --install build/host-debug --prefix \"\${PREFIX_HOST}\"
        cmake -S examples/consume_package -B build/consume-host -DCMAKE_PREFIX_PATH=\"\${PREFIX_HOST}\"
        cmake --build build/consume-host -j$(jobs)
        ./build/consume-host/hephaestus_consume_smoke
    "
    run_arm "
        for soc in stm32f407 stm32f746 zynq7000; do
            preset=\"cross-\${soc}-release\"
            prefix=\"\${PWD}/install/hephaestus-\${soc}\"
            rm -rf \"\${prefix}\" \"build/consume-\${soc}\"
            cmake --preset \"\${preset}\"
            cmake --build --preset \"\${preset}\" -j$(jobs)
            cmake --install \"build/\${preset}\" --prefix \"\${prefix}\"
            cmake -S examples/consume_package -B \"build/consume-\${soc}\" \
                -G Ninja \
                -DCMAKE_TOOLCHAIN_FILE=\"\${PWD}/cmake/toolchains/arm-none-eabi-gcc.cmake\" \
                -DCMAKE_PREFIX_PATH=\"\${prefix}\"
            cmake --build \"build/consume-\${soc}\" -j$(jobs)
        done
    "
}

cmd_tidy() {
    echo "=== [build] clang-tidy ==="
    run_host '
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
    examples)     cmd_examples ;;
    emulate)      cmd_emulate ;;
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
