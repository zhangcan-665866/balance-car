# Host tests and independent board image only. No flashing.
param([switch]$Tune)
$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath "$PSScriptRoot\..\.."
$out = if ($Tune) { 'build/InnerTune' } else { 'build/InnerSim' }
New-Item -ItemType Directory -Force -Path $out | Out-Null
$env:Path = "C:/mingw64/bin;$env:Path"
$logic = @('Lab/InnerSim/Sim.c','App/Balance.c','App/PID.c','App/Car.c','App/Text.c')
$flags = @()
if ($Tune) {
    $flags += '-DR4_PD_TUNE'
    $logic += 'App/Remote.c'
}
& C:/mingw64/bin/gcc.exe -std=c11 -Wall -Wextra -Werror -IApp @flags Lab/InnerSim/test.c @logic -lm -o "$out/test.exe"
if ($LASTEXITCODE) { exit $LASTEXITCODE }
& "./$out/test.exe"
if ($LASTEXITCODE) { exit $LASTEXITCODE }
$tool = '.tools/gcc/bin/arm-none-eabi-'
$sources = $logic + @('Lab/InnerSim/main.c','Hardware/Clock.c','Hardware/KeyLED.c',
    'Hardware/Motor.c','Hardware/MPU6050.c','Hardware/OLED.c','Hardware/Font.c',
    'Hardware/MyI2C.c','Start/hooks.c','Start/system_stm32f10x.c','Start/startup_stm32f103xb.s')
if ($Tune) { $sources += 'Hardware/Serial.c' }
$sources += Get-ChildItem -Path Library -Filter '*.c' -File | ForEach-Object { "Library/$($_.Name)" }
& "${tool}gcc.exe" -mcpu=cortex-m3 -mthumb -mfloat-abi=soft -g3 -Os -std=c11 -Wall -Wextra -Werror `
    -ffunction-sections -fdata-sections -DSTM32F10X_MD -DUSE_STDPERIPH_DRIVER -DHSE_VALUE=8000000 `
    -IApp -IHardware -IStart -ILibrary @flags @sources '-TStart/F103C8.ld' -nostartfiles `
    '--specs=nano.specs' '--specs=nosys.specs' "-Wl,--gc-sections,-Map=$out/InnerSim.map" -lm -o "$out/InnerSim.elf"
if ($LASTEXITCODE) { exit $LASTEXITCODE }
# Without LTO, unused actuator functions must be discarded by the linker.
& "${tool}objdump.exe" -t "$out/InnerSim.elf" | Out-File "$out/symbols.txt" -Encoding ascii
if ($LASTEXITCODE) { exit $LASTEXITCODE }
$symbols = Get-Content "$out/symbols.txt"
if ($Tune -and -not ($symbols -match '\sSerial_Poll$')) { throw 'Missing serial control' }
if ($symbols -match '\s(Motor_Set|Motor_Init|Car_Key|Balance_Outer|TIM_CtrlPWMOutputs)$') { throw 'Unexpected motor control code' }
foreach ($name in 'Motor_Lock','Balance_Inner','Sim_Update') {
    if (-not ($symbols -match "\s$name$")) { throw "Missing $name" }
}
& "${tool}objcopy.exe" -O ihex "$out/InnerSim.elf" "$out/InnerSim.hex"
if ($LASTEXITCODE) { exit $LASTEXITCODE }
& "${tool}size.exe" "$out/InnerSim.elf"
exit $LASTEXITCODE
