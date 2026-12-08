# Distribution and installation

This repository contains three independently versioned implementations:
C++ core, Python bindings, and MicroPython. The C++ distribution is being
prepared for version 1.0.3; MicroPython currently retains version 1.0.0.

## Arduino
Before registry acceptance, install a ZIP of the repository in the Arduino IDE.
Run `arduino-lint --library-manager submit` and compile the ESP32 example.
After the tagged release and acceptance, use `arduino-cli lib install LoRaMESH`.

## PlatformIO
Before publishing, set `lib_deps = https://github.com/elcereza/LoRaMESH.git`
in platformio.ini (or pin a tested tag). Inspect the package with
`pio pkg pack`; publish with `pio pkg publish` after logging in.

## MicroPython
After the distribution changes are merged:
```python
import mip
mip.install("github:elcereza/LoRaMESH/micropython/package.json")
```
Or use `mpremote mip install github:elcereza/LoRaMESH/micropython/package.json`.
The self-hosted manifest is not an acceptance into micropython-lib.

## ESP-IDF
The repository root is a component. Add the repository as a Git dependency
or copy it to your project's components/loramesh directory. Include
`LoRaMESH.h` and initialize the UART driver before constructing the adapter.
The registry namespace and name must be confirmed before upload.

## STM32CubeIDE / HAL
Add src/core/LoRaMESH.cpp to the C++ build; add src/ to the include path.
Enable the HAL adapter by defining STM32 (for Cube-generated main.h),
or define LORAMESH_STM32_HAL_HEADER to a quoted family header, e.g.
`"stm32l4xx_hal.h"`. Configure the UART and provide RX ring-buffer callbacks.
The adapter is header-only; the core does not need a HAL dependency.
This is source integration, not an approved STM32Cube expansion pack.

## Linux / Raspberry Pi
```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
sudo cmake --install build
```
For a consuming CMake project:
```cmake
find_package(LoRaMESH CONFIG REQUIRED)
target_link_libraries(my_app PRIVATE LoRaMESH::loramesh)
```
For Python: `python3 -m pip install loramesh` (use a virtual environment).
These instructions do not imply inclusion in Debian or Raspberry Pi OS apt repositories.

## Release gates
Validate Arduino lint and ESP32 compilation, PlatformIO packaging, MicroPython
installation/import on hardware, ESP-IDF build, STM32 HAL build with the intended
family header, and native CMake build/install/consumer integration before release.
