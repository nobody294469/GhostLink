# Build GhostLink firmware and (with -Flash) program the NUCLEO-G0B1RE over ST-LINK.
#   powershell -ExecutionPolicy Bypass -File build.ps1 [-Flash]
param([switch]$Flash)
$ErrorActionPreference = 'Stop'
Set-Location $PSScriptRoot
$env:Path = [Environment]::GetEnvironmentVariable('Path','Machine') + ';' + [Environment]::GetEnvironmentVariable('Path','User')
New-Item -ItemType Directory -Force build | Out-Null

$flags = @('-mcpu=cortex-m0plus','-mthumb','-Os','-g','-Wall','-Wextra','-ffreestanding',
           '-ffunction-sections','-fdata-sections','--specs=nano.specs','-nostartfiles',
           '-Wl,--gc-sections','-T','stm32g0b1.ld','-Wl,-Map=build/ghostlink.map')
& arm-none-eabi-gcc @flags startup.c uart.c ghostlink.c main.c -o build/ghostlink.elf
if ($LASTEXITCODE) { throw 'compile failed' }
& arm-none-eabi-size build/ghostlink.elf
& arm-none-eabi-objcopy -O binary build/ghostlink.elf build/ghostlink.bin

if ($Flash) {
    & openocd -f interface/stlink.cfg -f target/stm32g0x.cfg -c "program build/ghostlink.elf verify reset exit"
    if ($LASTEXITCODE) { throw 'flash failed' }
}
