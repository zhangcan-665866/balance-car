param([switch]$Tune,[switch]$Run3,[switch]$Run10)
$flags=@()
if ($Tune) { $flags=@("-DR4_GROUND_TUNE") }
$testFile="Lab/InnerEasy/test.c"
if ($Run3 -or $Run10) {
    $flags=@("-DR4_GROUND_TUNE","-DR4_RUN3")
    $testFile="Lab/InnerEasy/testRun3.c"
}
if ($Run10) { $flags += "-DR4_RUN10" }
# Host tests and independent board image only. No flashing.
$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath "$PSScriptRoot\..\.."
$out = if ($Run10) { "build/Run10" } elseif ($Run3) { "build/Run3" } elseif ($Tune) { "build/GroundTune" } else { "build/InnerEasy" }
New-Item -ItemType Directory -Force -Path $out | Out-Null
$env:Path = "C:/mingw64/bin;$env:Path"
$logic = @('Lab/InnerEasy/Trial.c','App/Balance.c','App/PID.c','App/Car.c','App/Text.c','App/Remote.c')
& C:/mingw64/bin/gcc.exe -std=c11 -Wall -Wextra -Werror @flags -DR4_EASY -ILab/InnerEasy -IApp $testFile @logic -lm -o "$out/test.exe"
if ($LASTEXITCODE) { exit $LASTEXITCODE }
& "./$out/test.exe"
if ($LASTEXITCODE) { exit $LASTEXITCODE }
$tool = '.tools/gcc/bin/arm-none-eabi-'
$sources = $logic + @('Lab/InnerEasy/main.c','Hardware/Clock.c','Hardware/Serial.c','Hardware/KeyLED.c',
    'Hardware/Encoder.c','Hardware/Motor.c','Hardware/MPU6050.c','Hardware/OLED.c','Hardware/Font.c',
    'Hardware/MyI2C.c','Start/hooks.c','Start/system_stm32f10x.c','Start/startup_stm32f103xb.s')
$sources += Get-ChildItem -Path Library -Filter '*.c' -File | ForEach-Object { "Library/$($_.Name)" }
& "${tool}gcc.exe" -mcpu=cortex-m3 -mthumb -mfloat-abi=soft -g3 -Os -std=c11 -Wall -Wextra -Werror `
    -ffunction-sections -fdata-sections -DSTM32F10X_MD -DUSE_STDPERIPH_DRIVER -DHSE_VALUE=8000000 `
    @flags -DR4_EASY -ILab/InnerEasy -IApp -IHardware -IStart -ILibrary @sources '-TStart/F103C8.ld' -nostartfiles `
    '--specs=nano.specs' '--specs=nosys.specs' "-Wl,--gc-sections,-Map=$out/InnerEasy.map" -lm -o "$out/InnerEasy.elf"
if ($LASTEXITCODE) { exit $LASTEXITCODE }
# Without LTO, unused outer-loop  functions must be discarded by the linker.
& "${tool}objdump.exe" -t "$out/InnerEasy.elf" | Out-File "$out/symbols.txt" -Encoding ascii
if ($LASTEXITCODE) { exit $LASTEXITCODE }
$symbols = Get-Content "$out/symbols.txt"
if ($symbols -match '\s(Car_Key|Balance_Outer)$') { throw 'Unexpected motor control code' }
foreach ($name in 'Motor_Lock','Balance_Inner','Trial_Step','Motor_Stop','Motor_Set','Remote_Byte','Serial_Poll') {
    if (-not ($symbols -match "\s$name$")) { throw "Missing $name" }
}
& "${tool}objcopy.exe" -O ihex "$out/InnerEasy.elf" "$out/InnerEasy.hex"
if ($LASTEXITCODE) { exit $LASTEXITCODE }
& "${tool}size.exe" "$out/InnerEasy.elf"
exit $LASTEXITCODE






