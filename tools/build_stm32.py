"""Build the unchanged STM32F429 project without machine-specific IDE paths."""
from __future__ import annotations

import argparse
import os
from pathlib import Path
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[1]
PROJECT = ROOT / "stm32"
HAL_SOURCES = (
    "stm32f4xx_hal", "stm32f4xx_hal_cortex", "stm32f4xx_hal_dma",
    "stm32f4xx_hal_dma_ex", "stm32f4xx_hal_exti", "stm32f4xx_hal_flash",
    "stm32f4xx_hal_flash_ex", "stm32f4xx_hal_flash_ramfunc", "stm32f4xx_hal_gpio",
    "stm32f4xx_hal_nand", "stm32f4xx_hal_nor", "stm32f4xx_hal_pccard",
    "stm32f4xx_hal_pwr", "stm32f4xx_hal_pwr_ex", "stm32f4xx_hal_rcc",
    "stm32f4xx_hal_rcc_ex", "stm32f4xx_hal_sdram", "stm32f4xx_hal_sram",
    "stm32f4xx_hal_uart", "stm32f4xx_ll_fmc",
)


def executable(name: str, bin_dir: str | None) -> str:
    search = str(Path(bin_dir)) + os.pathsep + os.environ.get("PATH", "") if bin_dir else None
    found = shutil.which("arm-none-eabi-" + name, path=search)
    if not found:
        raise SystemExit("Arm GNU toolchain not found; use --gcc-bin or ARM_GCC_BIN.")
    return found


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gcc-bin", default=os.environ.get("ARM_GCC_BIN"))
    args = parser.parse_args()
    gcc = executable("gcc", args.gcc_bin)
    objcopy = executable("objcopy", args.gcc_bin)
    size = executable("size", args.gcc_bin)
    output = ROOT / "build" / "stm32"
    output.mkdir(parents=True, exist_ok=True)
    subprocess.run([gcc, "--version"], check=True)
    arch = ["-mcpu=cortex-m4", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard", "-mthumb"]
    includes = ["Core/Inc", "Core/Src", "Drivers/STM32F4xx_HAL_Driver/Inc",
                "Drivers/STM32F4xx_HAL_Driver/Inc/Legacy", "Drivers/CMSIS/Include",
                "Drivers/CMSIS/Device/ST/STM32F4xx/Include"]
    flags = arch + ["-std=c11", "-DDEBUG", "-DUSE_HAL_DRIVER", "-DSTM32F429xx",
                    "-Og", "-g", "-Wall", "-ffunction-sections", "-fdata-sections",
                    "-funsigned-char", "--specs=nano.specs", "--specs=nosys.specs"]
    flags += ["-I" + str(PROJECT / item) for item in includes]
    sources = sorted((PROJECT / "Core/Src").glob("*.c"))
    sources += sorted((PROJECT / "Core/Startup").glob("*.s"))
    sources += [PROJECT / "Drivers/STM32F4xx_HAL_Driver/Src" / (name + ".c") for name in HAL_SOURCES]
    objects = []
    for source in sources:
        obj = output / "obj" / source.relative_to(PROJECT).with_suffix(".o")
        obj.parent.mkdir(parents=True, exist_ok=True)
        language = ["-x", "assembler-with-cpp"] if source.suffix == ".s" else []
        subprocess.run([gcc, *flags, *language, "-c", str(source), "-o", str(obj)], check=True)
        objects.append(str(obj))
    elf = output / "Apollo_LCD.elf"
    subprocess.run([gcc, *arch, "--specs=nano.specs", "--specs=nosys.specs",
                    "-T", str(PROJECT / "STM32F429IGTX_FLASH.ld"),
                    "-Wl,--gc-sections", "-Wl,--print-memory-usage",
                    "-Wl,-Map=" + str(output / "Apollo_LCD.map"),
                    *objects, "-Wl,--start-group", "-lc", "-lm", "-Wl,--end-group",
                    "-o", str(elf)], check=True)
    for fmt, suffix in (("ihex", ".hex"), ("binary", ".bin")):
        subprocess.run([objcopy, "-O", fmt, str(elf), str(elf.with_suffix(suffix))], check=True)
    subprocess.run([size, str(elf)], check=True)
    print("Built:", elf)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
