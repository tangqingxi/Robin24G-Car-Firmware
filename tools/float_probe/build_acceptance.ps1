param(
    [string]$SourceRoot = '',
    [string]$OutDir = 'E:\tmp\float_probe_build',
    [string]$Toolchain = 'E:\Tools\TelinkIoTStudio\opt\tc32',
    [string[]]$Define = @()
)

# 从版本管理中的源码构建软浮点库和验收镜像。
$ErrorActionPreference = 'Stop'
$repo = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
if (-not $SourceRoot) { $SourceRoot = $repo }
$SourceRoot = (Resolve-Path -LiteralPath $SourceRoot).Path
$Toolchain = (Resolve-Path -LiteralPath $Toolchain).Path
$OutDir = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($OutDir)
if ($OutDir -eq $SourceRoot -or $OutDir.StartsWith($SourceRoot + '\', [StringComparison]::OrdinalIgnoreCase)) {
    throw 'build output must be outside source'
}
$sf = Join-Path $SourceRoot 'tools\float_probe\softfloat3'
$gcc = Join-Path $Toolchain 'bin\tc32-elf-gcc.exe'
$ar = Join-Path $Toolchain 'bin\tc32-elf-ar.exe'
$buildDir = Join-Path $OutDir ('probe_' + [guid]::NewGuid().ToString('N'))
$obj = Join-Path $buildDir 'sfobj'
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
foreach ($name in @('softfloat_raiseFlags.c', 'SoftFloat64.c', 'SoftFloatGcc.c', 'f32_div_recip.c')) {
    & $gcc -c -O2 -std=gnu99 -fpack-struct @incs (Join-Path $sf $name) `
        -o (Join-Path $obj ($name -replace '\.c$', '.o'))
    if ($LASTEXITCODE -ne 0) { throw "编译失败: $name" }
}
$library = Join-Path $obj 'libsoftfloat.a'
$objects = @(Get-ChildItem -LiteralPath $obj -File -Filter '*.o' | Sort-Object Name | ForEach-Object FullName)
& $ar rcs $library @objects
if ($LASTEXITCODE -ne 0) { throw 'libsoftfloat.a 打包失败' }

$builder = Join-Path $repo 'tools\build_tc32_flight.py'
$defineArgs = @()
foreach ($d in $Define) { $defineArgs += ('--define=' + $d) }
python -B $builder --source-root $SourceRoot --toolchain $Toolchain `
    --out-dir $buildDir --probe-library $library @defineArgs
if ($LASTEXITCODE -ne 0) { throw 'FloatProbe 构建失败' }
