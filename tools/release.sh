#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>
#
# Local release packager for Hephaestus (archives + SHA256SUMS.txt in dist/).

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
cd "${ROOT_DIR}"

usage() {
    cat <<'EOF'
Usage: ./tools/release.sh <command> [options]

Commands:
  package [VERSION]   Build MinSizeRel packages for all 4 SoCs + SHA256SUMS.txt into dist/
  next-version        Print the next auto-bumped SemVer tag based on existing git tags
  -h, --help          Show this help message
EOF
}

resolve_next_version() {
    local latest
    latest="$(git tag --list 'v[0-9]*.[0-9]*.[0-9]*' --sort=-v:refname | head -n 1 || true)"
    if [[ -z "${latest}" ]]; then
        echo "v0.2.0"
        return
    fi
    local base="${latest#v}"
    local major minor patch
    IFS='.' read -r major minor patch <<< "${base%%[-+]*}"
    echo "v${major}.${minor}.$((patch + 1))"
}

normalize_tag() {
    local raw="$1"
    [[ "${raw}" == v* ]] || raw="v${raw}"
    if ! [[ "${raw}" =~ ^v[0-9]+\.[0-9]+\.[0-9]+([-.][0-9A-Za-z.]+)?$ ]]; then
        echo "Error: invalid SemVer tag '${raw}'" >&2
        exit 1
    fi
    echo "${raw}"
}

run_in_nix() {
    if command -v nix >/dev/null 2>&1 && [[ -z "${IN_NIX_SHELL:-}" ]]; then
        nix develop --command bash -euo pipefail -c "$1"
    else
        bash -euo pipefail -c "$1"
    fi
}

cmd_package() {
    local tag
    if [[ $# -ge 1 ]]; then
        tag="$(normalize_tag "$1")"
    else
        tag="$(resolve_next_version)"
    fi

    echo "=== [release] Packaging Hephaestus ${tag} ==="
    rm -rf dist build/release-pkg
    mkdir -p dist build/release-pkg

    run_in_nix "
        for entry in stm32f207:stm32f207zgt6 stm32f407:stm32f407zgt6 stm32h743:stm32h743iit6 zynq7000:zynq7000; do
            short=\"\${entry%%:*}\"
            soc=\"\${entry#*:}\"
            preset=\"cross-\${short}-release\"
            prefix=\"\${PWD}/build/release-pkg/install-\${soc}\"
            pkg=\"hephaestus-${tag}-\${soc}\"

            cmake --preset \"\${preset}\"
            cmake --build --preset \"\${preset}\" -j
            cmake --build --preset \"\${preset}\" --target hephaestus_verify_no_alloc
            cmake --build --preset \"\${preset}\" --target hephaestus_report_footprint \
                | tee \"build/release-pkg/footprint-\${soc}.md\"

            rm -rf \"\${prefix}\"
            cmake --install \"build/\${preset}\" --prefix \"\${prefix}\"

            mkdir -p \"dist/\${pkg}\"
            cp -a \"\${prefix}/.\" \"dist/\${pkg}/\"
            cp LICENSE README.md \"build/release-pkg/footprint-\${soc}.md\" \"dist/\${pkg}/\"
            tar -C dist -czf \"dist/\${pkg}.tar.gz\" \"\${pkg}\"
            rm -rf \"dist/\${pkg}\"
        done
    "

    (cd dist && sha256sum *.tar.gz > SHA256SUMS.txt)
    echo "=== [release] Created local release tarballs in dist/ ==="
    ls -lh dist/
    cat dist/SHA256SUMS.txt
}

CMD="${1:-}"
if [[ -z "${CMD}" ]]; then
    usage
    exit 0
fi
shift

case "${CMD}" in
    package)      cmd_package "$@" ;;
    next-version) resolve_next_version ;;
    -h|--help)    usage ;;
    *)
        echo "Unknown command: ${CMD}" >&2
        usage >&2
        exit 1
        ;;
esac
