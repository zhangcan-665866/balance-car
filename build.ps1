param([ValidateSet('board','lab','check')][string]$Target = 'board')
$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath $PSScriptRoot
New-Item -ItemType Directory -Path build -Force | Out-Null

if ($Target -ne 'board') {
    $mingw = 'C:/mingw64/bin'
    $env:Path = "$mingw;$env:Path"
    & "$mingw/gcc.exe" -std=c11 -g3 -O0 -Wall -Wextra -Werror -DPC_LAB -ILab -IApp Lab/CarTest.c Lab/lesson.c Lab/SimGPIO.c Hardware/KeyLED.c App/Car.c App/Balance.c App/PID.c App/Remote.c App/Text.c -o build/CarTest.exe -lm
    if ($LASTEXITCODE) { exit $LASTEXITCODE }
    if ($Target -eq 'check') {
        & ./build/CarTest.exe
        if ($LASTEXITCODE) { exit $LASTEXITCODE }
    }
    if ($Target -eq 'lab') { exit 0 }
}

$tool = "$PSScriptRoot/.tools/gcc/bin/arm-none-eabi-"
$common = @('-mcpu=cortex-m3','-mthumb','-mfloat-abi=soft','-g3','-gdwarf-4','-O0',
            '-ffunction-sections','-fdata-sections','-DSTM32F10X_MD','-DUSE_STDPERIPH_DRIVER',
            '-DHSE_VALUE=8000000','-IApp','-IHardware','-IStart','-ILibrary')
$sources = Get-ChildItem -Path App,Hardware,Library,Start -Filter '*.c' -File | ForEach-Object {
    $_.Directory.Name + '/' + $_.Name
}
& "${tool}gcc.exe" @common -std=c11 -Wall -Wextra -Werror @sources Start/startup_stm32f103xb.s '-TStart/F103C8.ld' '-nostartfiles' '--specs=nano.specs' '--specs=nosys.specs' '-Wl,--gc-sections,-Map=build/R4.map,--print-memory-usage' -lm -o build/R4.elf
if ($LASTEXITCODE) { exit $LASTEXITCODE }
& "${tool}objcopy.exe" -O ihex build/R4.elf build/R4.hex
if ($LASTEXITCODE) { exit $LASTEXITCODE }
& "${tool}objcopy.exe" -O binary build/R4.elf build/R4.bin
if ($LASTEXITCODE) { exit $LASTEXITCODE }
& "${tool}size.exe" build/R4.elf
exit $LASTEXITCODE
