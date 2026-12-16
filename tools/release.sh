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
  next-version        Print the next independent Hephaestus tag (v0.1.0 until one exists)
  list                Print local tags and the next independent version. Does not publish
  resolve-tag [VER]   Normalize VER, or print next-version. Rejects predecessor tags
  notes TAG [OUT]     Write release notes for TAG without creating a tag or a GitHub Release
  gate                Decide whether a commit may be published. Does not publish
  check               Validate the release safeguards and any local dist checksums. Does not publish
  runners             Report whether Hephaestus has an online self-hosted runner. Does not register one
  trigger [VERSION]   Dispatch the GitHub Release workflow. Refuses unless HEPHAESTUS_RELEASE_PUBLISH=1
  -h, --help          Show this help message
EOF
}

# Version names from predecessor development. They are not Hephaestus
# releases and are not tags in this repository.
predecessor_tag() {
    case "$1" in
        v0.4.0|v0.16.0) return 0 ;;
        *) return 1 ;;
    esac
}

project_version() {
    sed -n 's/^[[:space:]]*VERSION[[:space:]]\{1,\}\([0-9][0-9]*\.[0-9][0-9]*\.[0-9][0-9]*\).*/\1/p' \
        CMakeLists.txt | head -n 1
}

semver_greater() {
    local a1 a2 a3 b1 b2 b3
    IFS='.' read -r a1 a2 a3 <<< "$1"
    IFS='.' read -r b1 b2 b3 <<< "$2"
    if ((10#${a1} > 10#${b1})); then return 0; fi
    if ((10#${a1} < 10#${b1})); then return 1; fi
    if ((10#${a2} > 10#${b2})); then return 0; fi
    if ((10#${a2} < 10#${b2})); then return 1; fi
    ((10#${a3} > 10#${b3}))
}

resolve_next_version() {
    local tag latest=""
    while IFS= read -r tag; do
        [[ -n "${tag}" ]] || continue
        if predecessor_tag "${tag}"; then
            continue
        fi
        if [[ "${tag}" =~ ^v[0-9]+\.[0-9]+\.[0-9]+$ ]]; then
            latest="${tag}"
            break
        fi
    done < <(git tag --list 'v[0-9]*.[0-9]*.[0-9]*' --sort=-v:refname || true)
    if [[ -z "${latest}" ]]; then
        echo "v0.1.0"
        return
    fi
    local declared
    declared="$(project_version || true)"
    if [[ "${declared}" =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]] && semver_greater "${declared}" "${latest#v}"; then
        echo "v${declared}"
        return
    fi
    local base="${latest#v}"
    local major minor patch
    IFS='.' read -r major minor patch <<< "${base%%[-+]*}"
    echo "v${major}.${minor}.$((patch + 1))"
}

resolve_tag() {
    local tag
    if [[ $# -ge 1 && -n "$1" ]]; then
        tag="$(normalize_tag "$1")"
    else
        tag="$(resolve_next_version)"
    fi
    if predecessor_tag "${tag}"; then
        echo "Refusing predecessor tag ${tag}. Independent Hephaestus releases start at v0.1.0." >&2
        exit 1
    fi
    echo "${tag}"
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
    if [[ -n "${IN_NIX_SHELL:-}" ]] || command -v arm-none-eabi-g++ >/dev/null 2>&1; then
        bash -euo pipefail -c "$1"
    elif command -v nix >/dev/null 2>&1; then
        nix develop --command bash -euo pipefail -c "$1"
    else
        bash -euo pipefail -c "$1"
    fi
}

cmd_list() {
    git tag -l 'v*'
    echo "next: $(resolve_next_version)"
}

cmd_notes() {
    local tag out
    if [[ $# -lt 1 ]]; then
        echo "Error: notes requires a tag" >&2
        exit 1
    fi
    tag="$(normalize_tag "$1")"
    if predecessor_tag "${tag}"; then
        echo "Refusing notes for predecessor tag ${tag}." >&2
        exit 1
    fi
    out="${2:-dist/RELEASE_NOTES.md}"
    mkdir -p "$(dirname "${out}")"
    {
        echo "## Release Artifacts"
        echo
        echo "- \`hephaestus-${tag}-stm32f207zgt6.tar.gz\` — STM32F207 MinSizeRel libraries and headers"
        echo "- \`hephaestus-${tag}-stm32f407zgt6.tar.gz\` — STM32F407 MinSizeRel libraries and headers"
        echo "- \`hephaestus-${tag}-stm32f746zgt6.tar.gz\` — STM32F746 MinSizeRel libraries and headers"
        echo "- \`hephaestus-${tag}-stm32h743iit6.tar.gz\` — STM32H743 MinSizeRel libraries and headers"
        echo "- \`hephaestus-${tag}-zynq7000.tar.gz\` — Zynq-7000 MinSizeRel libraries and headers"
        echo "- \`SHA256SUMS.txt\` — SHA-256 checksums for all archives"
        echo
        local soc
        for soc in stm32f207zgt6 stm32f407zgt6 stm32f746zgt6 stm32h743iit6 zynq7000; do
            local footprint="build/release-pkg/footprint-${soc}.md"
            if [[ -f "${footprint}" ]]; then
                echo "## Static footprint (${soc})"
                echo
                cat "${footprint}"
                echo
            fi
        done
        local qual="${ROOT_DIR}/docs/release/${tag}.md"
        if [[ -f "${qual}" ]]; then
            echo
            cat "${qual}"
        fi
    } > "${out}"
    echo "[release] Wrote ${out} (no tag, no GitHub Release)."
}

cmd_gate() {
    local event="${HEPHAESTUS_RELEASE_EVENT:-}"
    local sha="${HEPHAESTUS_RELEASE_SHA:-}"
    if [[ -z "${event}" || -z "${sha}" ]]; then
        echo "Error: gate requires HEPHAESTUS_RELEASE_EVENT and HEPHAESTUS_RELEASE_SHA" >&2
        exit 1
    fi
    local pulls_json="${HEPHAESTUS_PULLS_JSON:-}"
    local runs_json="${HEPHAESTUS_CI_RUNS_JSON:-}"
    local tmp_pulls="" tmp_runs=""
    if [[ "${event}" == "workflow_run" && -z "${pulls_json}" ]]; then
        if ! command -v gh >/dev/null 2>&1; then
            echo "Error: gh is required to read merged pull requests" >&2
            exit 1
        fi
        tmp_pulls="$(mktemp)"
        if ! gh api "repos/${GITHUB_REPOSITORY}/commits/${sha}/pulls" > "${tmp_pulls}"; then
            echo "Error: failed to read pull requests for ${sha}" >&2
            exit 1
        fi
        pulls_json="${tmp_pulls}"
    fi
    if [[ "${event}" == "workflow_dispatch" && -z "${runs_json}" ]]; then
        if ! command -v gh >/dev/null 2>&1; then
            echo "Error: gh is required to read CI runs" >&2
            exit 1
        fi
        tmp_runs="$(mktemp)"
        if ! gh api "repos/${GITHUB_REPOSITORY}/actions/workflows/ci.yml/runs?head_sha=${sha}&event=push&status=success&per_page=20" \
            --jq '.workflow_runs' > "${tmp_runs}"; then
            echo "Error: failed to read CI runs for ${sha}" >&2
            exit 1
        fi
        runs_json="${tmp_runs}"
    fi
    local decision
    decision="$(python3 "${ROOT_DIR}/tools/release_gate.py" \
        --event "${event}" \
        --sha "${sha}" \
        --ci-conclusion "${HEPHAESTUS_CI_CONCLUSION:-}" \
        --ci-event "${HEPHAESTUS_CI_EVENT:-}" \
        --ci-head-branch "${HEPHAESTUS_CI_HEAD_BRANCH:-}" \
        --ci-repository "${HEPHAESTUS_CI_REPOSITORY:-}" \
        --repository "${GITHUB_REPOSITORY:-}" \
        --pulls-json "${pulls_json}" \
        --runs-json "${runs_json}")"
    printf '%s\n' "${decision}"
    if [[ -n "${GITHUB_OUTPUT:-}" ]]; then
        printf '%s\n' "${decision}" | grep -E '^(should_release|release_sha)=' >> "${GITHUB_OUTPUT}"
    fi
    if [[ -n "${tmp_pulls}" ]]; then
        rm -f "${tmp_pulls}"
    fi
    if [[ -n "${tmp_runs}" ]]; then
        rm -f "${tmp_runs}"
    fi
}

cmd_check() {
    echo "=== [release] Local check: no tag and no GitHub Release ==="
    local workflow=".github/workflows/release.yml"
    local gate="tools/release_gate.py"
    [[ -f "${workflow}" && -f "${gate}" ]] || {
        echo "Error: missing release workflow or gate" >&2
        exit 1
    }
    local needle
    for needle in "workflow_run:" "workflow_dispatch:" "should_release" "gh release create" "prerelease" "release.sh gate" "actions: read"; do
        if ! grep -q "${needle}" "${workflow}"; then
            echo "Error: ${workflow} is missing ${needle}" >&2
            exit 1
        fi
    done
    if ! grep -q "merge_commit_sha" "${gate}"; then
        echo "Error: ${gate} does not require the merged commit" >&2
        exit 1
    fi
    if git rev-parse -q --verify refs/tags/v0.4.0 >/dev/null \
        || git rev-parse -q --verify refs/tags/v0.16.0 >/dev/null; then
        echo "Error: predecessor tags v0.4.0 and v0.16.0 must not be in this repository." >&2
        exit 1
    fi
    local tag independent="" existing
    tag="$(resolve_next_version)"
    if predecessor_tag "${tag}"; then
        echo "Error: next version ${tag} is a predecessor tag" >&2
        exit 1
    fi
    while IFS= read -r existing; do
        [[ -n "${existing}" ]] || continue
        if predecessor_tag "${existing}"; then
            continue
        fi
        if [[ "${existing}" =~ ^v[0-9]+\.[0-9]+\.[0-9]+$ ]]; then
            independent="${existing}"
            break
        fi
    done < <(git tag --list 'v[0-9]*.[0-9]*.[0-9]*' --sort=-v:refname || true)
    if [[ -z "${independent}" && "${tag}" != "v0.1.0" ]]; then
        echo "Error: with no independent release tags, next version must be v0.1.0 (got ${tag})" >&2
        exit 1
    fi
    if (resolve_tag "v0.16.0" >/dev/null 2>&1); then
        echo "Error: resolve-tag accepted predecessor v0.16.0" >&2
        exit 1
    fi
    normalize_tag "${tag}" >/dev/null
    if (normalize_tag "not-a-version" >/dev/null 2>&1); then
        echo "Error: normalize_tag accepted an invalid version" >&2
        exit 1
    fi
    local fixture sha="aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa"
    fixture="$(mktemp)"
    printf '%s\n' '[{"head_sha":"'"${sha}"'","head_branch":"main","event":"push","conclusion":"success","name":"CI","path":".github/workflows/ci.yml"}]' > "${fixture}"
    local dispatch
    dispatch="$(HEPHAESTUS_RELEASE_EVENT=workflow_dispatch HEPHAESTUS_RELEASE_SHA="${sha}" HEPHAESTUS_CI_RUNS_JSON="${fixture}" cmd_gate)"
    if ! grep -q 'should_release=true' <<< "${dispatch}"; then
        echo "Error: manual dispatch with a green main CI run was refused" >&2
        echo "${dispatch}" >&2
        exit 1
    fi
    printf '%s\n' '[{"head_sha":"'"${sha}"'","head_branch":"feature","event":"push","conclusion":"success","name":"CI"}]' > "${fixture}"
    dispatch="$(HEPHAESTUS_RELEASE_EVENT=workflow_dispatch HEPHAESTUS_RELEASE_SHA="${sha}" HEPHAESTUS_CI_RUNS_JSON="${fixture}" cmd_gate)"
    if ! grep -q 'should_release=false' <<< "${dispatch}"; then
        echo "Error: manual dispatch accepted CI that did not run on main" >&2
        exit 1
    fi
    printf '%s\n' '[{"merged_at":"2026-12-08T00:00:00Z","merge_commit_sha":"'"${sha}"'","base":{"ref":"main"}}]' > "${fixture}"
    local auto
    auto="$(HEPHAESTUS_RELEASE_EVENT=workflow_run HEPHAESTUS_RELEASE_SHA="${sha}" HEPHAESTUS_CI_CONCLUSION=success HEPHAESTUS_CI_EVENT=push HEPHAESTUS_CI_HEAD_BRANCH=main HEPHAESTUS_PULLS_JSON="${fixture}" cmd_gate)"
    if ! grep -q 'should_release=true' <<< "${auto}"; then
        echo "Error: a pull request merged to main was refused" >&2
        echo "${auto}" >&2
        exit 1
    fi
    printf '%s\n' '[{"merged_at":"2026-12-08T00:00:00Z","merge_commit_sha":"'"${sha}"'","base":{"ref":"develop"}}]' > "${fixture}"
    auto="$(HEPHAESTUS_RELEASE_EVENT=workflow_run HEPHAESTUS_RELEASE_SHA="${sha}" HEPHAESTUS_CI_CONCLUSION=success HEPHAESTUS_CI_EVENT=push HEPHAESTUS_CI_HEAD_BRANCH=main HEPHAESTUS_PULLS_JSON="${fixture}" cmd_gate)"
    if ! grep -q 'should_release=false' <<< "${auto}"; then
        echo "Error: a pull request merged to another branch was accepted" >&2
        exit 1
    fi
    rm -f "${fixture}"
    if [[ -f dist/SHA256SUMS.txt ]]; then
        (cd dist && sha256sum -c SHA256SUMS.txt)
        local soc archive
        for soc in stm32f207zgt6 stm32f407zgt6 stm32f746zgt6 stm32h743iit6 zynq7000; do
            archive="hephaestus-${tag}-${soc}.tar.gz"
            if ! grep -q "${archive}" dist/SHA256SUMS.txt; then
                echo "Error: dist checksums do not list ${archive}" >&2
                exit 1
            fi
        done
        if grep -E 'hephaestus-v0\.(4\.0|16\.0)' dist/SHA256SUMS.txt >/dev/null; then
            echo "Error: dist checksums still name a predecessor version" >&2
            exit 1
        fi
        local plain="${tag#v}"
        local version_cmake
        version_cmake="$(tar -xOf "dist/hephaestus-${tag}-stm32f407zgt6.tar.gz" \
            "hephaestus-${tag}-stm32f407zgt6/lib/cmake/hephaestus/hephaestusConfigVersion.cmake")"
        if ! grep -q "set(PACKAGE_VERSION \"${plain}\")" <<< "${version_cmake}"; then
            echo "Error: CMake package version is not ${plain}" >&2
            exit 1
        fi
    else
        echo "[release] dist/SHA256SUMS.txt is absent; checksum verification skipped."
    fi
    cmd_notes "${tag}" dist/RELEASE_NOTES.local.md
    if grep -q "gh release create" dist/RELEASE_NOTES.local.md; then
        echo "Error: local notes must not publish" >&2
        exit 1
    fi
    if ! grep -q "hephaestus-${tag}-stm32f407zgt6.tar.gz" dist/RELEASE_NOTES.local.md; then
        echo "Error: release notes do not name the ${tag} packages" >&2
        exit 1
    fi
    echo "[release] Proposed tag ${tag}. Predecessor version names stay refused."
    echo "[release] Local check passed. Nothing was tagged or published."
}

cmd_runners() {
    local repo="${HEPHAESTUS_RUNNER_REPO:-Mrunmoy/hephaestus}"
    echo "=== [release] Runner check for ${repo} (no registration) ==="
    if ! command -v gh >/dev/null 2>&1; then
        echo "Error: gh is not installed." >&2
        exit 1
    fi
    local online
    online="$(gh api "repos/${repo}/actions/runners" --jq '[.runners[] | select(.status=="online") | select(any(.labels[]; .name=="self-hosted")) | select(any(.labels[]; .name=="Linux" or .name=="linux")) | select(any(.labels[]; .name=="X64" or .name=="x64")) | select(any(.labels[]; .name=="hephaestus"))] | length')"
    echo "[release] Online runners with self-hosted, linux, x64, hephaestus: ${online}"
    if [[ "${online}" -lt 1 ]]; then
        echo "[release] No matching runner is registered for ${repo}." >&2
        exit 1
    fi
    echo "[release] A matching runner is online for ${repo}."
}

cmd_trigger() {
    if [[ "${HEPHAESTUS_RELEASE_PUBLISH:-}" != "1" ]]; then
        echo "Refusing to dispatch a GitHub Release. Set HEPHAESTUS_RELEASE_PUBLISH=1 only after explicit approval." >&2
        exit 2
    fi
    if ! command -v gh >/dev/null 2>&1; then
        echo "Error: gh is not installed." >&2
        exit 1
    fi
    local tag="" prerelease="false"
    while [[ $# -gt 0 ]]; do
        case "$1" in
            --prerelease) prerelease="true" ;;
            *) tag="$(normalize_tag "$1")" ;;
        esac
        shift
    done
    gh workflow run Release --ref main -f "version=${tag}" -f "prerelease=${prerelease}"
}

cmd_package() {
    local tag
    tag="$(resolve_tag "${1:-}")"

    echo "=== [release] Packaging Hephaestus ${tag} ==="
    rm -rf dist build/release-pkg
    mkdir -p dist build/release-pkg

    run_in_nix "
        for entry in stm32f207:stm32f207zgt6 stm32f407:stm32f407zgt6 stm32f746:stm32f746zgt6 stm32h743:stm32h743iit6 zynq7000:zynq7000; do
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

            mkdir -p \"dist/\${pkg}/startup\"
            cp -a \"\${prefix}/.\" \"dist/\${pkg}/\"
            cp -a examples \"dist/\${pkg}/examples\"
            cp -a hw_tests/startup/. \"dist/\${pkg}/startup/\"
            cp LICENSE README.md CONTRIBUTING.md \"build/release-pkg/footprint-\${soc}.md\" \"dist/\${pkg}/\"
            git rev-parse HEAD > \"dist/\${pkg}/BUILD_COMMIT\"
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
    list)         cmd_list ;;
    resolve-tag)  resolve_tag "$@" ;;
    notes)        cmd_notes "$@" ;;
    gate)         cmd_gate "$@" ;;
    check)        cmd_check "$@" ;;
    runners)      cmd_runners "$@" ;;
    trigger)      cmd_trigger "$@" ;;
    -h|--help)    usage ;;
    *)
        echo "Unknown command: ${CMD}" >&2
        usage >&2
        exit 1
        ;;
esac
