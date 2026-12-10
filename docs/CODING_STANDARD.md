# Hephaestus Coding Standard

Applies to every C++, Assembly, CMake, and Python source under `include/`, `src/`, `tests/`, `hw_tests/`, `examples/`, and `tools/`. Enforced mechanically via `.clang-format`, `.clang-tidy`, `cmake/hephaestus.cmake`, and `tools/check_no_alloc.py`.

## 1. Language & Freestanding Constraints

- **C++20** (`-std=c++20`), zero non-standard compiler extensions in headers/sources except where documented in SoC linker/startup or architecture barriers.
- **No dynamic memory allocation** in `include/` and `src/` (`malloc`, `calloc`, `realloc`, `free`, allocating `new`/`delete`, `std::vector`, `std::string`, `std::function`, etc.). Verified on compiled static archives by `tools/check_no_alloc.py`.
- **No exceptions** (`-fno-exceptions`) and **no RTTI** (`-fno-rtti`), verified by `tools/check_no_alloc.py` (`__cxa_*`, `__gxx_personality_v0`, `__dynamic_cast`).
- **No mandatory OS dependencies**: driver cores must compile and execute on bare-metal, RTOS kernels, authorised user-space device windows, and host simulators with zero OS headers.
- **No preprocessor target branching in `.cpp` files**: separate SoC implementations by directory (`src/<soc>/`) and capability descriptor structs, not `#ifdef STM32...` inside implementation files.

## 2. SOLID Principles & Dependency Injection

- **MMIO bus injection**: driver classes access peripheral registers through an injected `mmio_bus` interface (`include/hephaestus/core/mmio_bus.hpp`) rather than hardcoded `reinterpret_cast` addresses inside logic methods.
- **Platform environment injection**: critical sections (`irq_guard_policy`), interrupt routing (`irq_controller`), clock gating (`clock_gate`), DMA cache maintenance (`dma_cache_ops`), and monotonic timing (`monotonic_clock`) are injected dependencies. Privileged instructions (`cpsid`, `mrc`/`mcr`, RCC/SLCR writes) live solely in platform bindings, never inside portable IP driver logic (allowing safe user-space device windows when `clock_gate == nullptr`).
- **Explicit resource ownership**: drivers own a bounded, non-copyable state object with explicit `init()` / `deinit()` / `release()` and non-silent contention checks (`error::k_busy`).
- **Separation of mechanism and protocol**: Hephaestus owns bus/register/DMA/IRQ mechanisms; higher-level USB Chapter 9/classes (Iris), networking (Charon), and SD/FS protocols (Atlas) remain external consumers.

## 3. Naming & Style (Aligned with Charon & Iris)

| Element | Style | Example |
|---|---|---|
| Files, folders | `snake_case` | `stm32_i2c_v1.cpp`, `mmio_bus.hpp` |
| Namespaces | `snake_case`, rooted at `hephaestus` | `hephaestus::core`, `hephaestus::drivers`, `hephaestus::hal` |
| Classes, structs, enums | `snake_case` | `pl330_dma`, `i2c_config`, `sdio_error` |
| Methods, functions, vars | `snake_case` | `transfer_sync()`, `timeout_us` |
| Private/protected members | `m_` + `snake_case` | `m_bus`, `m_owned` |
| Constants | `k_` + `snake_case` | `k_ok`, `k_max_burst_bytes` |
| Template parameters | `PascalCase` | `template <typename FrameType>` |
| Macros (only if unavoidable) | `SCREAMING_SNAKE_CASE` | `HEPHAESTUS_VERSION_MAJOR` |

- Event / IRQ callbacks use intent names (`on_rx_ready`, `on_link_change`, `on_complete`), not bare `cb`.
- Formatting: Allman braces, 4-space indent, 100-column max, left-aligned pointers (`uint8_t* ptr`), sorted includes without `..` relative paths.

## 4. Safety, Bounds & Error Propagation

- Every status-returning or resource-query API is marked `[[nodiscard]]`.
- **Never silence errors with `(void)` casts or `[[maybe_unused]]`.** If `release`, `stop`, or `stop_dma` fails, return that status. `k_device_owned` means the caller must not reuse the buffer. A `void` HAL facade does not report driver status; callers that must observe ownership use the driver API. Do not return `ok` / `true` from unimplemented stubs (`error::k_no_sys` or `*_error::unsupported` only).
- **No unbounded hardware loops**: every register poll loop must use a bounded monotonic deadline or deterministic iteration ceiling and return an explicit timeout status while leaving hardware/DMA quiesced.
- **Overflow-safe bounds arithmetic**: check address/length/index bounds (`addr <= max && len <= max - addr`) before integer addition.
- **Explicit memory barriers and cache maintenance**: DMA descriptor / buffer handoffs must execute DMB/DSB and cache clean/invalidate boundaries matching silicon rules (`UG585`, `PM0253`, `ARMv7-A`).
- **Doxygen + spec provenance**: headers use `@file`/`@brief`/`@param`/`@return` Doxygen comments; non-obvious register sequences cite exact manual/errata sections (e.g. `RM0090 §27.3.3`, `UG585 §16.3.4`, `EN247`).

## 5. Comments, Git, and publication

- Headers say what the interface guarantees. Implementation comments explain hardware, errata, ordering, or ownership. Do not restate the next line.
- Commit subjects use `feat(scope):`, `fix(scope):`, `docs(scope):`, `test(scope):`, `refactor(scope):`, `build(scope):`, `ci(scope):`, or `chore(scope):`.
- `./tools/build.sh` and `./tools/release.sh` are the routine workflow. `./tools/release.sh package` writes local archives and does not publish. GitHub release `v0.1.0` is the published independent release. Another release still requires `HEPHAESTUS_RELEASE_PUBLISH=1` on `./tools/release.sh trigger`. A direct push does not publish.
- Downloaded standards stay in gitignored `references/`. Do not commit vendor PDFs.
