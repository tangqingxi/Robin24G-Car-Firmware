param(
    [string]$ProjectRoot = '',
    [string]$OutDir = 'E:\tmp\float_probe_build'
)

# 从现有飞控工程复制临时工程，编译 SoftFloat 和 FloatProbe 验收镜像。
$ErrorActionPreference = 'Stop'
$repo = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
if (-not $ProjectRoot) { $ProjectRoot = Join-Path $repo 'telink_b85m_platform_src1015\project\tlsr_tc32\tc122x\Robin_24G_Car_Flash' }
$sf = Join-Path $PSScriptRoot 'softfloat3'
$gcc = 'E:\Tools\TelinkIoTStudio\opt\tc32\bin\tc32-elf-gcc.exe'
$ar = 'E:\Tools\TelinkIoTStudio\opt\tc32\bin\tc32-elf-ar.exe'
$make = 'E:\Tools\TelinkIoTStudio\mingw\bin\mingw32-make.exe'
$env:PATH = 'E:\Tools\TelinkIoTStudio\opt\tc32\bin;E:\Tools\TelinkIoTStudio\bin;E:\Tools\TelinkIoTStudio\mingw\bin;' + $env:PATH
$obj = Join-Path $OutDir 'sfobj'
$project = Join-Path (Split-Path $ProjectRoot) 'Robin_24G_Car_FloatProbeBuild'

if (Test-Path $OutDir) { Remove-Item $OutDir -Recurse -Force }
New-Item -ItemType Directory -Force $obj | Out-Null

$srcNames = @(
    'softfloat_state.c', 'f32_add.c', 'f32_sub.c', 'f32_mul.c',
    'f32_div.c', 'f32_sqrt.c', 'f32_eq.c', 'f32_lt.c', 'f32_le.c',
    'i32_to_f32.c', 'ui32_to_f32.c', 'f32_to_i32.c',
    's_addMagsF32.c', 's_subMagsF32.c', 's_mulAddF32.c',
    's_normSubnormalF32Sig.c', 's_normRoundPackToF32.c',
    's_roundPackToF32.c', 's_shiftRightJam32.c', 's_roundToI32.c',
    's_countLeadingZeros32.c', 's_countLeadingZeros64.c',
    's_countLeadingZeros8.c', 's_shiftRightJam64.c',
    's_shortShiftRightJam64.c', 's_approxRecipSqrt32_1.c',
    's_approxRecipSqrt_1Ks.c'
)
$incs = @("-I$sf", "-I$sf\source", "-I$sf\source\include")
foreach ($name in $srcNames) {
    & $gcc -c -O2 -std=gnu99 -fpack-struct @incs (Join-Path $sf "source\$name") `
        -o (Join-Path $obj ($name -replace '\.c$', '.o'))
    if ($LASTEXITCODE -ne 0) { throw "编译失败: $name" }
}
foreach ($name in @('s_commonNaNToF32UI.c', 's_propagateNaNF32UI.c')) {
    & $gcc -c -O2 -std=gnu99 -fpack-struct @incs (Join-Path $sf "source\8086\$name") `
        -o (Join-Path $obj ($name -replace '\.c$', '.o'))
    if ($LASTEXITCODE -ne 0) { throw "编译失败: $name" }
}
foreach ($name in @('softfloat_raiseFlags.c', 'SoftFloat64.c', 'SoftFloatGcc.c')) {
    & $gcc -c -O2 -std=gnu99 -fpack-struct @incs (Join-Path $sf $name) `
        -o (Join-Path $obj ($name -replace '\.c$', '.o'))
    if ($LASTEXITCODE -ne 0) { throw "编译失败: $name" }
}
& $ar rcs (Join-Path $obj 'libsoftfloat.a') (Get-ChildItem $obj\*.o | ForEach-Object FullName)
if ($LASTEXITCODE -ne 0) { throw 'libsoftfloat.a 打包失败' }

if (Test-Path $project) { Remove-Item $project -Recurse -Force }
Copy-Item $ProjectRoot $project -Recurse
$mk = Join-Path $project 'vendor\Robin_24G_Car\subdir.mk'
$text = [IO.File]::ReadAllText($mk)
$nl = "`r`n"
$text = $text.Replace('../../../../demo/vendor/Robin_24G_Car/UserRxdFunc.c \', '../../../../demo/vendor/Robin_24G_Car/UserRxdFunc.c \' + $nl + '../../../../demo/vendor/Robin_24G_Car/FloatProbe.c \')
$text = $text.Replace('./vendor/Robin_24G_Car/UserRxdFunc.o \', './vendor/Robin_24G_Car/UserRxdFunc.o \' + $nl + './vendor/Robin_24G_Car/FloatProbe.o \')
$text = $text.Replace('-DC_FLIGHT_BARO_EN=0', '-DC_FLIGHT_BARO_EN=0 -DC_FLOAT_PROBE=1')
$text += @'

vendor/Robin_24G_Car/FloatProbe.o: ../../../../demo/vendor/Robin_24G_Car/FloatProbe.c vendor/Robin_24G_Car/subdir.mk
	@echo 'Building file: $<'
	@echo 'Invoking: TC32 Compiler'
	tc32-elf-gcc -ffunction-sections -fdata-sections -I../../../../chip/tc122x/drivers -I../../../../demo/vendor/toy_common -I../../../../demo/vendor/common/tc122x/calibration -I../../../../demo/vendor/common/common -I../../../../demo/vendor/Robin_24G_Car -I../../../../common -DMCU_CORE_TC122X=1 -DBOOTLOADER_ENABLE=1 -DFPGA=0 -DFLASH_ENABLE=1 -DROBIN_24G_CAR=1 -DC_FLIGHT_CONTROL_EN=1 -DC_FLIGHT_BARO_EN=0 -DC_FLOAT_PROBE=1 -Wall -O2 -fpack-struct -fshort-enums -finline-small-functions -std=gnu99 -fshort-wchar -fms-extensions -c -o"$@" "$<"
	@echo 'Finished building: $<'
	@echo ' '
'@
[IO.File]::WriteAllText($mk, $text, (New-Object Text.UTF8Encoding($false)))
Copy-Item (Join-Path $obj 'libsoftfloat.a') (Join-Path $project 'libsoftfloat.a') -Force

Set-Location $project
& $make clean 2>&1 | Out-Null
$ErrorActionPreference = 'Continue'
& $make LIBS='libsoftfloat.a -ldriver_tc122x_flash' all *> (Join-Path $OutDir 'build.log')
$ErrorActionPreference = 'Stop'
$bin = Join-Path $project 'Robin_24G_Car_Flash.bin'
if (!(Test-Path $bin)) { throw '未生成 BIN' }
$out = Join-Path $OutDir 'Robin_24G_Car_float_probe_acceptance.bin'
Copy-Item $bin $out -Force
$h = Get-FileHash $out -Algorithm SHA256
"$out $($h.Hash) $((Get-Item $out).Length)"
