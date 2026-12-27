param([ValidateSet('board','check','flash','deadzone','deadzone-flash')][string]$Target='board')
$ErrorActionPreference='Stop'
Set-Location -LiteralPath $PSScriptRoot
$out='build'
$scan=$Target -like 'deadzone*'
if ($scan) { $out='build/deadzone' }
New-Item -ItemType Directory -Force -Path $out | Out-Null
$env:Path = "C:/mingw64/bin;$env:Path"
$logic = @('App/Trial.c','App/Balance.c','App/PID.c','App/Car.c','App/Text.c','App/Remote.c','App/Settings.c')
$tests=@('Tests/ControlTest.c','Tests/FlashTest.c')
if ($scan) {
    $logic=@('Lab/Deadzone/Scan.c')
    $tests=@('Lab/Deadzone/test.c')
}
& C:/mingw64/bin/gcc.exe -std=c11 -Wall -Wextra -Werror -IApp @tests @logic -lm -o "$out/test.exe"
if ($LASTEXITCODE) { exit $LASTEXITCODE }
& "./$out/test.exe"
if ($LASTEXITCODE) { exit $LASTEXITCODE }
$tool = '.tools/gcc/bin/arm-none-eabi-'
$sources = $logic + @('App/main.c','Hardware/SettingsFlash.c','Hardware/Clock.c','Hardware/Serial.c','Hardware/KeyLED.c',
    'Hardware/Encoder.c','Hardware/Motor.c','Hardware/MPU6050.c','Hardware/OLED.c','Hardware/Font.c',
    'Hardware/MyI2C.c','Start/hooks.c','Start/system_stm32f10x.c','Start/startup_stm32f103xb.s')
if ($scan) {
    $sources = $logic + @('Lab/Deadzone/main.c','Hardware/Clock.c','Hardware/KeyLED.c',
        'Hardware/Encoder.c','Hardware/Motor.c','Hardware/OLED.c','Hardware/Font.c',
        'Hardware/MyI2C.c','Start/hooks.c','Start/system_stm32f10x.c','Start/startup_stm32f103xb.s')
}
$sources += Get-ChildItem -Path Library -Filter '*.c' -File | ForEach-Object { "Library/$($_.Name)" }
& "${tool}gcc.exe" -mcpu=cortex-m3 -mthumb -mfloat-abi=soft -g3 -Os -std=c11 -Wall -Wextra -Werror `
    -ffunction-sections -fdata-sections -DSTM32F10X_MD -DUSE_STDPERIPH_DRIVER -DHSE_VALUE=8000000 `
    -IApp -IHardware -IStart -ILibrary @sources '-TStart/F103C8.ld' -nostartfiles `
    '--specs=nano.specs' '--specs=nosys.specs' "-Wl,--gc-sections,-Map=$out/R4.map" -lm -o "$out/R4.elf"
if ($LASTEXITCODE) { exit $LASTEXITCODE }
# Without LTO, unused outer-loop  functions must be discarded by the linker.
& "${tool}objdump.exe" -t "$out/R4.elf" | Out-File "$out/symbols.txt" -Encoding ascii
if ($LASTEXITCODE) { exit $LASTEXITCODE }
$symbols = Get-Content "$out/symbols.txt"
if ($symbols -match '\s(Car_Key|Balance_Outer)$') { throw 'Unexpected motor control code' }
$required=@('Balance_Inner','Trial_Step','Remote_Byte','Serial_Poll')
if ($scan) {
    $required=@('Scan_Step','Encoder_Delta')
    if ($symbols -match '\s(Trial_Step|SettingsFlash_Write|Balance_Inner)$') { throw 'Unexpected application in scan firmware' }
}
foreach ($name in $required + @('Motor_Lock','Motor_Stop','Motor_Set')) {
    if (-not ($symbols -match "\s$name$")) { throw "Missing $name" }
}
& "${tool}objcopy.exe" -O ihex "$out/R4.elf" "$out/R4.hex"
if ($LASTEXITCODE) { exit $LASTEXITCODE }
& "${tool}objcopy.exe" -O binary "$out/R4.elf" "$out/R4.bin"
if ($LASTEXITCODE) { exit $LASTEXITCODE }
& "${tool}size.exe" "$out/R4.elf"
if ($LASTEXITCODE) { exit $LASTEXITCODE }
if ($Target -in 'flash','deadzone-flash') {
    # Use the board-tested ST-LINK transport. Do not start a GDB server.
    if ((Get-Item "$out/R4.bin").Length -gt 62KB) { throw 'Firmware overlaps PID storage' }
    & ./.tools/ocd/bin/openocd.exe -s .tools/ocd/openocd/scripts `
        -f interface/stlink-hla.cfg -c "transport select hla_swd" -f target/stm32f1x.cfg `
        -c "adapter speed 400; gdb port disabled; tcl port disabled; telnet port disabled; program $out/R4.elf verify reset exit"
    if ($LASTEXITCODE) { exit $LASTEXITCODE }
    Write-Host 'R4: flash verified, target reset. If DEBUG LOCK remains, disconnect ST-LINK and power-cycle the board.'
}
exit 0
