param(
    [string]$BaseRoot = '',
    [string]$SplitRoot = '',
    [string]$OutDir = $env:TEMP
)

# 使用同一组输入逐拍比较搬目录前后的飞控状态。
$ErrorActionPreference = 'Stop'
$Repo = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
if (-not $SplitRoot) { $SplitRoot = $Repo }
$RunDir = Join-Path $OutDir ('robin_chain_' + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Force $RunDir | Out-Null
if (-not $BaseRoot) {
    # 提取已带回放观测接口的搬目录前源码。
    $Sdk = 'telink_b85m_platform_src1015'
    $zip = Join-Path $RunDir 'baseline.zip'
    $BaseRoot = Join-Path $RunDir 'baseline'
    git -C $Repo archive --format=zip --output=$zip 9b1d522 -- `
        "$Sdk/common" "$Sdk/chip/tc122x/drivers" `
        "$Sdk/demo/vendor/common/common" "$Sdk/demo/vendor/Robin_24G_Car"
    if ($LASTEXITCODE -ne 0) { throw '无法提取搬目录前的源码' }
    Expand-Archive -LiteralPath $zip -DestinationPath $BaseRoot
}
$gcc = (Get-Command gcc -ErrorAction SilentlyContinue).Source
if (-not $gcc) { $gcc = 'D:\app\Visual Studio Code2025\c\MinGW\bin\gcc.exe' }
$replay = Join-Path $PSScriptRoot 'replay_imu_chain.c'

function Build-Chain([string]$root, [string]$name)
{
    $car = Join-Path $root 'telink_b85m_platform_src1015\demo\vendor\Robin_24G_Car'
    $flight = Join-Path $car 'flight'
    if (Test-Path -LiteralPath $flight -PathType Container) {
        $measurement = Join-Path $flight 'measurement'
        $estimation = Join-Path $flight 'estimation'
        $control = Join-Path $flight 'control'
        $app = Join-Path $car 'app'
        $board = Join-Path $car 'board'
        $diagnostics = Join-Path $flight 'diagnostics'
        if (-not (Test-Path -LiteralPath $app)) { $app = $car }
        if (-not (Test-Path -LiteralPath $board)) { $board = $car }
        if (-not (Test-Path -LiteralPath $diagnostics)) { $diagnostics = $car }
    } else {
        $flight = $measurement = $estimation = $control = $car
        $app = $board = $diagnostics = $car
    }
    $rc_input = Join-Path $app 'RcInput.c'
    if (-not (Test-Path -LiteralPath $rc_input)) {
        $rc_input = Join-Path $flight 'RcInput.c'
    }
    $ground_diag = Join-Path $diagnostics 'GroundDiag.c'
    if (-not (Test-Path -LiteralPath $ground_diag)) {
        $ground_diag = Join-Path $car 'GroundDiag.c'
    }
    $sources = @(
        $replay,
        (Join-Path $flight 'FlightLoop.c'),
        $rc_input,
        (Join-Path $flight 'FlightSafety.c'),
        (Join-Path $control 'MotorMixer.c'),
        (Join-Path $control 'AttitudeControl.c'),
        (Join-Path $control 'RateControl.c'),
        (Join-Path $estimation 'UserEuler.c'),
        $ground_diag
    )
    foreach ($source in @((Join-Path $measurement 'ImuMeasure.c'),
                         (Join-Path $estimation 'AttitudeEstimate.c'))) {
        if (Test-Path -LiteralPath $source -PathType Leaf) { $sources += $source }
    }
    $incs = @(
        "-I$(Join-Path $root 'telink_b85m_platform_src1015\common')",
        "-I$(Join-Path $root 'telink_b85m_platform_src1015\demo\vendor\common\common')",
        "-I$car", "-I$flight", "-I$measurement", "-I$estimation", "-I$control",
        "-I$app", "-I$board", "-I$diagnostics",
        "-I$(Join-Path $root 'telink_b85m_platform_src1015\chip\tc122x\drivers')"
    ) | Select-Object -Unique
    & $gcc -std=c99 -O2 -fno-builtin -Werror=format `
        -DFLIGHT_HOST_TEST=1 -DFLIGHT_STARTUP_TEST=1 `
        -DCLOCK_SYS_CLOCK_HZ=24000000 -DC_GROUND_UART_DIAG=1 -fpack-struct `
        @incs @sources -o (Join-Path $RunDir "imu_chain_$name.exe")
    if ($LASTEXITCODE -ne 0) { throw "$name 编译失败" }
}

function Invoke-Chain([string]$name)
{
    $exe = Join-Path $RunDir "imu_chain_$name.exe"
    $csv = Join-Path $RunDir "imu_chain_$name.csv"
    $log = Join-Path $RunDir "imu_chain_$name.err"
    $process = Start-Process -FilePath $exe -Wait -PassThru -WindowStyle Hidden `
        -RedirectStandardOutput $csv -RedirectStandardError $log
    if ($process.ExitCode -ne 0) { throw "$name 回放失败，详见 $log" }
    Get-Content -LiteralPath $csv
}

Build-Chain $BaseRoot 'base'
Build-Chain $SplitRoot 'split'
$base = @(Invoke-Chain 'base')
$split = @(Invoke-Chain 'split')
if ($base.Count -ne 600 -or $split.Count -ne 600) {
    throw "回放拍数异常：base=$($base.Count) split=$($split.Count)，输出目录 $RunDir"
}
for ($i = 0; $i -lt $base.Count; $i++) {
    if ($base[$i] -cne $split[$i]) {
        throw "第 $i 拍不同：$($base[$i]) / $($split[$i])，输出目录 $RunDir"
    }
}
"base=$($base.Count) split=$($split.Count) diff=0"
"输出目录：$RunDir"
