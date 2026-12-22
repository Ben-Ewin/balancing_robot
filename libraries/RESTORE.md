# Vendored build dependencies — provenance & restore

The folders in `libraries/`, plus `TM_MPU6050/` inside the firmware, are **third-party
open-source dependencies** that were downloaded to make the STM32 firmware
(`../MCHA3500_project_3429469_BenjaminEwin/stm32code_3429469/`) build. They are **not**
original coursework. The original course build pulled them from a separate
"MCHA Toolchain (Windows)" bundle that was lost in the move to Linux; this note records the
exact upstream sources and versions used to reconstruct them, and how to re-fetch them.

The firmware makefile references these by relative path (`../../libraries/…` and
`TM_MPU6050`). See `../README.md` §6 for the full explanation and build steps.

## What is vendored

| Folder | Source | Version | Notes |
|--------|--------|---------|-------|
| `libraries/STM32Cube_F4_FW` | https://github.com/STMicroelectronics/STM32CubeF4 | **v1.28.0** | HAL driver + CMSIS DSP headers + F446 device headers. **Trimmed** to the subset the makefile uses (see below). |
| `libraries/CMSIS_5` | https://github.com/ARM-software/CMSIS_5 | **5.3.0** | Core + RTOS2 headers. Sparse checkout of the include trees only. |
| `libraries/CMSIS-FreeRTOS` | https://github.com/ARM-software/CMSIS-FreeRTOS | **v10.0.1** | Chosen to match the recovered `RTE/_Target_1/port.c` (FreeRTOS Kernel V10.0.1). `Demo/` trimmed. |
| `libraries/Unity` | https://github.com/ThrowTheSwitch/Unity | **v2.5.2** | Host unit-test framework; referenced by the makefile but the test build is commented out. |
| `../MCHA3500_project_3429469_BenjaminEwin/stm32code_3429469/TM_MPU6050` | https://github.com/MaJerle/stm32fxxx-hal-libraries | master (2020-era) | MPU-6050 I2C driver. Reconstructed subset — see below. |

## Restore commands

### STM32Cube_F4_FW (full tree, ~2+ GB incl. submodules)
`STM32Cube_F4_FW/` here is trimmed to only `Drivers/STM32F4xx_HAL_Driver/{Src,Inc}`,
`Drivers/CMSIS/{Include, DSP/Include, Device/ST/STM32F4xx/Include, Lib/GCC}` (~40 MB). To
restore the complete package:

```sh
git clone --branch v1.28.0 --recurse-submodules \
  https://github.com/STMicroelectronics/STM32CubeF4 STM32Cube_F4_FW
```

Note: v1.28.0 no longer ships the prebuilt CMSIS-DSP archive the makefile links. The single
file `Drivers/CMSIS/Lib/GCC/libarm_cortexM4lf_math.a` was taken from **v1.27.1**:

```sh
curl -L -o STM32Cube_F4_FW/Drivers/CMSIS/Lib/GCC/libarm_cortexM4lf_math.a \
  https://github.com/STMicroelectronics/STM32CubeF4/raw/v1.27.1/Drivers/CMSIS/Lib/GCC/libarm_cortexM4lf_math.a
```

### CMSIS_5
```sh
git clone --branch 5.3.0 https://github.com/ARM-software/CMSIS_5
```

### CMSIS-FreeRTOS
```sh
git clone --branch v10.0.1 https://github.com/ARM-software/CMSIS-FreeRTOS
```

### Unity
```sh
git clone --branch v2.5.2 https://github.com/ThrowTheSwitch/Unity
```

### TM_MPU6050 (MPU-6050 driver)
```sh
git clone https://github.com/MaJerle/stm32fxxx-hal-libraries /tmp/tm
# From /tmp/tm/00-STM32_LIBRARIES copy into TM_MPU6050/:
#   tm_stm32_mpu6050.{c,h}  tm_stm32_i2c.{c,h}  tm_stm32_gpio.{c,h}
#   tm_stm32_rcc.{c,h}  stm32fxxx_hal.h  attributes.h
# plus a defines.h (the one from /tmp/tm/30-STM32Fxxx_MPU6050/User/defines.h is fine).
```

**Manual edit required:** in `TM_MPU6050/stm32fxxx_hal.h` uncomment `#define STM32F4xx`.
The makefile defines the *device* macro `STM32F446xx`, but the TM wrapper selects the HAL
*family* on `STM32F4xx`; without this it errors with "There is not selected STM32 family".

## Versions can be adjusted

These versions were chosen as a period match to the course's 2023 toolchain. The firmware is
not compile-tested against them (no `arm-none-eabi-gcc` on this machine). If a HAL call fails
to compile, try STM32CubeF4 **v1.27.1**. The FreeRTOS version should stay **v10.0.1** to
match the recovered `port.c`.
