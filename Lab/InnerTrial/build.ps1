# Host tests and independent board image only. No flashing.
$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath "$PSScriptRoot\..\.."
$out = 'build/InnerTrial'
New-Item -ItemType Directory -Force -Path $out | Out-Null
$env:Path = "C:/mingw64/bin;$env:Path"
$logic = @('Lab/InnerTrial/Trial.c','App/Balance.c','App/PID.c','App/Car.c','App/Text.c')
& C:/mingw64/bin/gcc.exe -std=c11 -Wall -Wextra -Werror -IApp Lab/InnerTrial/test.c @logic -lm -o "$out/test.exe"
if ($LASTEXITCODE) { exit $LASTEXITCODE }
& "./$out/test.exe"
if ($LASTEXITCODE) { exit $LASTEXITCODE }
$tool = '.tools/gcc/bin/arm-none-eabi-'
$sources = $logic + @('Lab/InnerTrial/main.c','Hardware/Clock.c','Hardware/KeyLED.c',
    'Hardware/Encoder.c','Hardware/Motor.c','Hardware/MPU6050.c','Hardware/OLED.c','Hardware/Font.c',
    'Hardware/MyI2C.c','Start/hooks.c','Start/system_stm32f10x.c','Start/startup_stm32f103xb.s')
$sources += Get-ChildItem -Path Library -Filter '*.c' -File | ForEach-Object { "Library/$($_.Name)" }
& "${tool}gcc.exe" -mcpu=cortex-m3 -mthumb -mfloat-abi=soft -g3 -Os -std=c11 -Wall -Wextra -Werror `
    -ffunction-sections -fdata-sections -DSTM32F10X_MD -DUSE_STDPERIPH_DRIVER -DHSE_VALUE=8000000 `
    -IApp -IHardware -IStart -ILibrary @sources '-TStart/F103C8.ld' -nostartfiles `
    '--specs=nano.specs' '--specs=nosys.specs' "-Wl,--gc-sections,-Map=$out/InnerTrial.map" -lm -o "$out/InnerTrial.elf"
if ($LASTEXITCODE) { exit $LASTEXITCODE }
# Without LTO, unused outer-loop and remote functions must be discarded by the linker.
& "${tool}objdump.exe" -t "$out/InnerTrial.elf" | Out-File "$out/symbols.txt" -Encoding ascii
if ($LASTEXITCODE) { exit $LASTEXITCODE }
$symbols = Get-Content "$out/symbols.txt"
if ($symbols -match '\s(Car_Key|Balance_Outer|Remote_Byte)$') { throw 'Unexpected motor control code' }
foreach ($name in 'Motor_Lock','Balance_Inner','Trial_Step','Motor_Stop','Motor_Set') {
    if (-not ($symbols -match "\s$name$")) { throw "Missing $name" }
}
& "${tool}objcopy.exe" -O ihex "$out/InnerTrial.elf" "$out/InnerTrial.hex"
if ($LASTEXITCODE) { exit $LASTEXITCODE }
& "${tool}size.exe" "$out/InnerTrial.elf"
exit $LASTEXITCODE

