# Run from project root. Builds only the unplugged-motor bench test. No flashing.
$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath "$PSScriptRoot\..\.."
$out = 'build/TB6612'
New-Item -ItemType Directory -Force -Path $out | Out-Null
$env:Path = "C:/mingw64/bin;$env:Path"
& C:/mingw64/bin/gcc.exe -std=c11 -Wall -Wextra -Werror Lab/TB6612/test.c -o "$out/check.exe"
if ($LASTEXITCODE) { exit $LASTEXITCODE }
& "./$out/check.exe"
if ($LASTEXITCODE) { exit $LASTEXITCODE }
$tool = '.tools/gcc/bin/arm-none-eabi-'
$sources = @('Lab/TB6612/main.c','Hardware/Clock.c','Hardware/KeyLED.c','Hardware/Motor.c',
             'Hardware/OLED.c','Hardware/MyI2C.c','Hardware/Font.c','Start/hooks.c',
             'Start/system_stm32f10x.c','Start/startup_stm32f103xb.s')
$sources += Get-ChildItem -Path Library -Filter '*.c' -File | ForEach-Object { "Library/$($_.Name)" }
& "${tool}gcc.exe" -mcpu=cortex-m3 -mthumb -mfloat-abi=soft -g3 -Os -flto -std=c11 -Wall -Wextra -Werror `
    -ffunction-sections -fdata-sections -DSTM32F10X_MD -DUSE_STDPERIPH_DRIVER -DHSE_VALUE=8000000 `
    -IApp -IHardware -IStart -ILibrary @sources '-TStart/F103C8.ld' -nostartfiles `
    '--specs=nano.specs' '--specs=nosys.specs' '-Wl,--gc-sections,--print-memory-usage' -o "$out/NoMotor.elf"
if ($LASTEXITCODE) { exit $LASTEXITCODE }
& "${tool}objcopy.exe" -O ihex "$out/NoMotor.elf" "$out/NoMotor.hex"
if ($LASTEXITCODE) { exit $LASTEXITCODE }
& "${tool}size.exe" "$out/NoMotor.elf"
exit $LASTEXITCODE
