# BARR-C:2018 firmware migration

Date: 25 November 2026 (Asia/Singapore).

This change applies BARR-C:2018 conventions to the project-owned firmware.
It is **not a declaration of complete, independently audited conformance**.
The mechanical checks below pass; the compatibility exceptions and remaining
manual review items are recorded explicitly rather than hidden by the formatter.

The reference is Barr Group's [Embedded C Coding Standard](https://barrgroup.com/embedded-c-coding-standard).
The initial formatter/tidy settings were adapted from the
[BARR-C tooling kit](https://github.com/netrinomike/barr-c/tree/main/2018).
Those tools implement a subset of the standard; they are not a certification.

## Scope

The checker covers 83 C/header files in `common`, the two Pico applications,
the camera monitor, the motor bench and the ESP32 application's `main` folder.
Local `config.h` and `wifi_secrets.h`, generated files, the Pico/ESP-IDF SDKs,
FatFs, VL53L1X and other third-party libraries are excluded. Python is outside
the C standard's scope; two maintained Python test harnesses were adjusted to
accept the new C formatting and helper structure.

## Changes

- A shared Allman-brace, four-space, LF, 80-column layout, with braces required
  for control statements. ESP32 formatting inherits the shared configuration.
- File descriptions, end-of-file comments, explicit `void` parameter lists
  and separate variable/member declarations.
- Private variable/parameter names expanded, with pointer, Boolean and global
  prefixes. SDK-owned symbols retain their required spelling.
- Fixed-width types and `<inttypes.h>` printing replace `long` casts and format
  assumptions. Bit operations use unsigned operands explicitly, including
  operands that C would otherwise promote from an unsigned byte to signed int.
- Named loop dimensions/iteration bounds replace literal endpoints.
- Large cooperative controller routines split into private stages. Context
  objects preserve state within a single call; this does not add threads,
  change the scheduling order, or introduce new mission behaviour.
- Missing switch defaults added without changing valid-state handling.
- The SD-card public declarations now match their implemented return types.
  SD SPI pin definitions remain in the implementation, avoiding the previous
  contradictory pin definitions in the public header.
- Compiler warnings/checks enabled for project sources, without applying the
  project warning policy to third-party implementation files.

Wire field names, packet layout/CRC, MQTT topics, map coordinates, mission
transitions, DFS priority, movement settings and timeout policy are retained.
The previously agreed journey-timeout redesign is not implemented by this work.

## Repeatable checks

Run from the repository root, with Python 3.10+ and clang-format 19+ available:

```powershell
python tools/check_barr_c.py --format
cmake --build build --target barr_c_check
cmake --build build --target mecanum_robot sensor_pico camera_uart_monitor imu_only_diagnostic
cmake --build build/mqtt-diagnostics --target mecanum_robot
```

Set `CLANG_FORMAT` or pass `--formatter` if the executable is not on PATH.
`--fix-format` applies formatting; the default check does not edit source.

The Python checker gates encoding/control characters, final newline/comment,
80-column lines, include guards, module spelling and prohibited type/storage
keywords. With `--format`, it also gates the shared formatter's output.
Compiler checks cover type/format mistakes, prototypes, uninitialized use,
missing switch defaults and other warnings. SDK headers can still produce
their own warnings; they have not been rewritten.

`.clang-tidy` is an **additional audit configuration**, not an assertion that
the complete tidy audit is clean. Its magic-number check is broader than
BARR-C's loop-endpoint rule, and its function-length check is a review aid.
Run it using the actual target's compilation database and ARM system headers.

## Compatibility exceptions and remaining manual review

| Area | Disposition |
| --- | --- |
| C dialect | Retain the existing C11 build and `_Static_assert` usage. |
| SDK entry points/configuration | Retain `app_main`, FreeRTOS callbacks, `FreeRTOSConfig.h`, SDK configuration macros and FatFs hook names. |
| Existing C interfaces | Existing public function/type/member names remain compatible. Mathematical coordinates and protocol members such as `x`, `y`, `id` and the existing Boolean/pointer member names are exceptions to strict variable naming. |
| Module identity | Existing names such as `onboard_dfs`/`onboard_drive` and `motor_config`/`motor_control` retain their shared first eight characters. They have not been renamed across build scripts and consumers. |
| Function size | Several startup, command-dispatch, calibration, serialization and image-processing routines still exceed a printed page. The main cooperative controller paths were split; the remaining routines require a separate, reviewed decomposition before claiming full structural compliance. |
| Function/procedure naming | Existing exported names, some long helper/type names and legacy mathematical locals require a further interface/naming review for strict length, prefix and descriptiveness rules. |
| Control flow | Early returns, bounded cleanup `goto` paths, existing nested branches and else-if chains remain. Full review against the standard's detailed control-flow preferences is still required. |
| Floating point | Existing exact-zero degeneracy tests and sensor invalid-value handling remain. Their numerical rationale needs explicit review before enforcing an unconditional float-equality ban. |
| Comments/module organization | File comments were added; detailed function contracts, include ordering/necessity and public/private definition ordering still require manual review. |
| Concurrency/hardware | `volatile`/critical-section/IRQ discipline, hardware access, cast intent, ownership and error-handling policies require an engineering review; formatting cannot establish them. |
| Dormant code | Existing disabled diagnostics and unused legacy state produce some warnings, particularly in Sensor Pico. They are not silently described as warning-free. |

These are explicit project deviations/review items, not statements that the
corresponding BARR-C rules have been satisfied. Full strict compliance remains
open until these items are resolved or accepted under the project's review policy.

## Verification

The delivered software was checked without a connected rover:

- Shared mechanical/style check: 83 files.
- 16 native C suites: mission, travel leg, map, target selection, approach,
  DFS, camera mapping/telemetry/UART protocol, IMU driver/sampler, obstacle
  classification, MQTT publication policy, normal/diagnostic stalled-transport
  queues and motor front-stop handling.
- 77 focused dashboard mission, camera-relay, ToF and map tests.
- RoboPico normal/diagnostic, Sensor Pico, camera UART monitor and IMU-only
  diagnostic targets rebuilt.
- Portable vision source compilation checked separately. A complete ESP32
  image and the FreeRTOS motor bench were not built: ESP-IDF/FreeRTOS build
  environments are unavailable here. No hardware, flashing or MQTT commands
  were used for validation.

Build logs and generated native harnesses are under `build/` and are not
source deliverables. See [the complete changed-file list](BARR_C_CHANGED_FILES.md)
for files changed by this migration, excluding earlier dashboard/feature edits.
