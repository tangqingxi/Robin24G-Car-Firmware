param(
    [string]$Gcc = 'gcc'
)

# 用主机 GCC 编译仓库内的 SoftFloat f32 源码并运行测试向量。
$ErrorActionPreference = 'Stop'
$here = $PSScriptRoot
$sf = Join-Path $here 'softfloat3'
$src = @(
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
) | ForEach-Object { Join-Path $sf "source\$_" }

$src += @(
    (Join-Path $sf 'source\8086\s_commonNaNToF32UI.c'),
    (Join-Path $sf 'source\8086\s_propagateNaNF32UI.c'),
    (Join-Path $sf 'softfloat_raiseFlags.c'),
    (Join-Path $sf 'SoftFloat64.c'),
    (Join-Path $sf 'SoftFloatGcc.c'),
    (Join-Path $sf 'f32_div_recip.c'),
    (Join-Path $here 'SoftFloatTest.c')
)

& $Gcc -std=c99 -O2 -I $sf -I (Join-Path $sf 'source') `
    -I (Join-Path $sf 'source\include') @src -o (Join-Path $env:TEMP 'softfloat_test.exe')
if ($LASTEXITCODE -ne 0) { throw 'SoftFloat host 编译失败' }
& (Join-Path $env:TEMP 'softfloat_test.exe')
if ($LASTEXITCODE -ne 0) { throw 'SoftFloat host 测试失败' }
