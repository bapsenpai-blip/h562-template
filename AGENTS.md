# AGENTS.md — h562-template (STM32H562VGT6 Fixed-Wing FC)

## 1. Scope & Toolchain
- Bare-metal firmware for **STM32H562VGT6** (Cortex-M33 @ 250 MHz, HSE 8 MHz, `-mfpu=fpv5-sp-d16 -mfloat-abi=hard`, C11).
- Build system: CMake + Ninja (`arm-none-eabi-gcc`), presets in `CMakePresets.json` (`Debug`, `Release`).
- App compiles with `-Wall -Wextra -Wshadow`.

## 2. Commands
- Configure: `cmake --preset Debug` (or `Release`)
- Build: `cmake --build --preset Debug`
- Output: `build/Debug/h562_app.elf` (+ `.hex`, `.bin`, `.map`)
- Host unit tests (AHRS/filter math): `bash tests/run_tests.sh`
- Flash / Live debug: use MCP `stm32` (`stm32_build_and_flash`, `serial_read`, `live_memory_read`).

## 3. Hard Invariants
- **GPDMA1 channel map (do not collide):**
  - `CH0`: I2C1 RX — BMP388 / QMC5883L (`PB6` SCL, `PB7` SDA)
  - `CH1`: USART3 RX — u-blox UBX GPS (`PB10` TX, `PB11` RX)
  - `CH2` / `CH3`: SPI1 RX / TX — ICM-45686 @ 1600 Hz FIFO STREAM (`PA5/PA6/PA7`)
  - `CH4` / `CH5`: USART1 TX / RX — MAVLink v2 @ 115200 bps (`PA9` TX, `PA10` RX)
- **TIM5**: 1 µs free-running timer (`250 MHz / 250`).
- **Sensor toggles** in `include/config.h`: `USE_BARO` (default on), `USE_GPS`, `USE_MAG`.
- No `HAL_Delay()` or blocking I/O inside ISRs or the 1600 Hz IMU path.
- Keep math/protocol modules (`mahony.c`, `quaternion.c`, `biquadfilter.c`, `mavlink_send.c`) decoupled from HAL registers so they remain host-testable.

## 4. Do Not Touch & Gotchas
- **DO NOT edit `drivers/`** (CMSIS + STM32H5 HAL submodules).
- Avoid editing vendor IMU driver (`include/imu/inv_imu_*.c`) unless fixing a verified bug.
- **Zero-guess hardware rule:**
  - Pinout / nets: verify against `MachCanhBang.kicad_sch` via MCP `kicad`.
  - ICM-45686 registers / FIFO: verify against `docs/ICM45686_STM32H562_GUIDE.md` and `TDK_DS_000577_ICM_45686.pdf`.

## 5. Done Gate
Before reporting completion:
1. `cmake --build --preset Debug` passes with 0 errors and no new warnings.
2. When modifying buffers, drivers, or core loop, report Flash/RAM impact from the build output or `.map`.
3. Run `bash tests/run_tests.sh` (must pass) for any change to AHRS, filters, or math modules.
