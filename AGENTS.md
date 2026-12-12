# Agent instructions

Follow [docs/CODING_STANDARD.md](docs/CODING_STANDARD.md). That file is the naming, freestanding, error, comment, and publication standard.

- Build, test, format, cross-compile, and package with `./tools/build.sh` and `./tools/release.sh`.
- A failed `stop`, `release`, or DMA abort that can leave hardware owning memory returns `k_device_owned`. Do not hide that result.
- Examples under `examples/` use public headers and `hephaestus::hal` / `hephaestus::drivers`. ZedBoard images do not link `board_pynq_z2.cpp`.
- Do not push, tag, or publish unless the owner asks. `./tools/release.sh trigger` stays refused without `HEPHAESTUS_RELEASE_PUBLISH=1`.
- Refuse version names `v0.4.0` and `v0.16.0`. They are not tags in this repository. The independent line starts at `v0.1.0`. When `CMakeLists.txt` `VERSION` is ahead of the latest tag, that declared version is the next release.
