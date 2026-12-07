# 关键回归：日志、CRC、boot 校验和 Python 工具。
# 运行：powershell -ExecutionPolicy Bypass -File tools\regression\run_key_regression.ps1
$ErrorActionPreference = 'Stop'
$Here = Split-Path -Parent $MyInvocation.MyCommand.Path
$Root = Resolve-Path (Join-Path $Here '..\..')
$Car = Join-Path $Root 'telink_b85m_platform_src1015\demo\vendor\Robin_24G_Car'
$Flight = Join-Path $Car 'flight'
$Measurement = Join-Path $Flight 'measurement'
$Estimation = Join-Path $Flight 'estimation'
$Control = Join-Path $Flight 'control'
$Diagnostics = Join-Path $Flight 'diagnostics'
$App = Join-Path $Car 'app'
$Board = Join-Path $Car 'board'
$Common = Join-Path $Root 'telink_b85m_platform_src1015\common'
$Drv = Join-Path $Root 'telink_b85m_platform_src1015\chip\tc122x\drivers'
$FwCommon = Join-Path $Root 'telink_b85m_platform_src1015\demo\vendor\common\common'
$Boot = Join-Path $Root 'telink_b85m_platform_src1015\demo\vendor\Robin_24G_Bootloader'
$Tmp = Join-Path $env:TEMP ('robin_regression_' + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Force $Tmp | Out-Null
Push-Location $Tmp
Copy-Item (Join-Path $Here 'fixtures\baro_real_v4_20261124.bin') `
    (Join-Path $Tmp 'v4_actual.bin')

$Gcc = (Get-Command gcc -ErrorAction SilentlyContinue).Source
if (-not $Gcc) {
    $Gcc = 'D:\app\Visual Studio Code2025\c\MinGW\bin\gcc.exe'
}
if (-not (Test-Path $Gcc)) {
    throw 'gcc not found'
}

function Invoke-Case([string]$Name, [string[]]$Sources, [string[]]$Definitions, [string[]]$RunArgs = @()) {
    $exe = Join-Path $Tmp ($Name + '.exe')
    $gccArgs = @('-std=c99', '-O2', '-fno-builtin') + $Definitions +
        @("-I$Common", "-I$FwCommon", "-I$Car", "-I$Flight", "-I$Measurement",
          "-I$Estimation", "-I$Control", "-I$Diagnostics", "-I$App", "-I$Board", "-I$Boot", "-I$Drv") + $Sources + @('-o', $exe, '-lm')
    & $Gcc @gccArgs
    if ($LASTEXITCODE -ne 0) { throw ($Name + ' compile failed') }
    & $exe @RunArgs
    if ($LASTEXITCODE -ne 0) { throw ($Name + ' run failed') }
}

try {
    Invoke-Case 'flash_crc' @(
        (Join-Path $Here 'test_flash_fw_check.c'),
        (Join-Path $Root 'telink_b85m_platform_src1015\demo\vendor\common\common\flash_fw_check.c')
    ) @('-DFLASH_FW_CHECK_HOST_TEST=1')

    Invoke-Case 'boot_validate' @(
        (Join-Path $Here 'test_boot_validate.c')
    ) @()

    Invoke-Case 'flight_order' @(
        (Join-Path $Here 'test_flight_order.c'),
        (Join-Path $Flight 'FlightLoop.c'),
        (Join-Path $Estimation 'AttitudeEstimate.c'),
        (Join-Path $Measurement 'ImuMeasure.c'),
        (Join-Path $App 'RcInput.c'),
        (Join-Path $Flight 'FlightSafety.c'),
        (Join-Path $Control 'AltHold.c'),
        (Join-Path $Diagnostics 'AzDiag.c'),
        (Join-Path $Control 'MotorMixer.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DFLIGHT_ORDER_TEST=1', '-fpack-struct')

    Invoke-Case 'ground_diag' @(
        (Join-Path $Here 'test_ground_diag.c'),
        (Join-Path $Diagnostics 'GroundDiag.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_GROUND_UART_DIAG=1', '-fpack-struct')

    Invoke-Case 'yaw_symmetry' @(
        (Join-Path $Here 'test_yaw_symmetry.c'),
        (Join-Path $Control 'RateControl.c'),
        (Join-Path $Control 'MotorMixer.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000', '-fpack-struct')

    Invoke-Case 'lpc2623_ready' @(
        (Join-Path $Here 'test_lpc2623_ready.c'),
        (Join-Path $Board 'PressSen_Lpc2623_Ready.c')
    ) @('-DBARO_BDT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000')

    Invoke-Case 'lpc2623_config' @(
        (Join-Path $Here 'test_lpc2623_config.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000')

    Invoke-Case 'baro_raw_uart' @(
        (Join-Path $Here 'test_baro_raw_uart.c'),
        (Join-Path $Diagnostics 'BaroRawUart.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DBARO_RAW_UART_HOST_TEST=1',
        '-DC_BARO_RAW_UART_DIAG=1', '-DCLOCK_SYS_CLOCK_HZ=24000000')

    Invoke-Case 'baro_comp_uart' @(
        (Join-Path $Here 'test_baro_comp_uart.c'),
        (Join-Path $Diagnostics 'BaroCompUart.c'),
        (Join-Path $Measurement 'BaroFixed.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DBARO_COMP_UART_HOST_TEST=1',
        '-DC_BARO_COMP_UART_DIAG=1', '-DCLOCK_SYS_CLOCK_HZ=24000000')

    Invoke-Case 'height_est_uart' @(
        (Join-Path $Here 'test_height_est_uart.c'),
        (Join-Path $Diagnostics 'HeightEstUart.c'),
        (Join-Path $Measurement 'BaroFixed.c'),
        (Join-Path $Estimation 'BaroAltitude.c'),
        (Join-Path $Estimation 'AlphaBetaAlt.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DHEIGHT_EST_UART_HOST_TEST=1',
        '-DC_HEIGHT_EST_UART_DIAG=1', '-DFLIGHT_TUNING_GROUP=1',
        '-DCLOCK_SYS_CLOCK_HZ=24000000')

    Invoke-Case 'motor_diag' @(
        (Join-Path $Here 'test_motor_diag.c'),
        (Join-Path $Diagnostics 'MotorDiag.c'),
        (Join-Path $Estimation 'AlphaBetaAlt.c'),
        (Join-Path $Estimation 'VerticalAccel.c'),
        (Join-Path $Estimation 'UserEuler.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DC_HEIGHT_EST_MOTOR_DIAG=1',
        '-DC_FLIGHT_CONTROL_EN=1', '-DC_FLIGHT_BARO_EN=1',
        '-DFLIGHT_TUNING_GROUP=1', '-DCLOCK_SYS_CLOCK_HZ=24000000')

    Invoke-Case 'z_diag' @(
        (Join-Path $Here 'test_motor_diag.c'),
        (Join-Path $Diagnostics 'MotorDiag.c'),
        (Join-Path $Estimation 'AlphaBetaAlt.c'),
        (Join-Path $Estimation 'VerticalAccel.c'),
        (Join-Path $Estimation 'UserEuler.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DC_HEIGHT_EST_MOTOR_DIAG=1',
        '-DC_HEIGHT_EST_Z_DIAG=1', '-DC_FLIGHT_CONTROL_EN=1',
        '-DC_FLIGHT_BARO_EN=1', '-DFLIGHT_TUNING_GROUP=1',
        '-DCLOCK_SYS_CLOCK_HZ=24000000')

    Invoke-Case 'alpha_beta_alt' @(
        (Join-Path $Here 'test_alpha_beta_alt.c'),
        (Join-Path $Estimation 'AlphaBetaAlt.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DALPHA_BETA_ALT_HOST_TEST=1',
        '-DFLIGHT_TUNING_GROUP=1', '-DCLOCK_SYS_CLOCK_HZ=24000000')

    Invoke-Case 'alpha_beta_alt_ki0' @(
        (Join-Path $Here 'test_alpha_beta_alt.c'),
        (Join-Path $Estimation 'AlphaBetaAlt.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DALPHA_BETA_ALT_HOST_TEST=1',
        '-DFLIGHT_TUNING_GROUP=1', '-DC_AB_KI_Q16=0',
        '-DCLOCK_SYS_CLOCK_HZ=24000000')

    Invoke-Case 'alpha_beta_alt_tau0' @(
        (Join-Path $Here 'test_alpha_beta_alt.c'),
        (Join-Path $Estimation 'AlphaBetaAlt.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DALPHA_BETA_ALT_HOST_TEST=1',
        '-DFLIGHT_TUNING_GROUP=1', '-DC_AB_OUTPUT_TAU_MS=0',
        '-DCLOCK_SYS_CLOCK_HZ=24000000')

    Invoke-Case 'baro_bdt' @(
        (Join-Path $Here 'test_baro_bdt.c'),
        (Join-Path $Diagnostics 'BaroBdt.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DBARO_BDT_HOST_TEST=1',
        '-DCLOCK_SYS_CLOCK_HZ=24000000', '-fpack-struct')

    Invoke-Case 'imu_measure' @(
        (Join-Path $Here 'test_imu_measure.c'),
        (Join-Path $Measurement 'ImuMeasure.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000')

    Invoke-Case 'baro_fixed' @(
        (Join-Path $Here 'test_baro_fixed.c'),
        (Join-Path $Measurement 'BaroFixed.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DBARO_BDT_HOST_TEST=1',
        '-DCLOCK_SYS_CLOCK_HZ=24000000', '-fpack-struct',
        '-ffunction-sections', '-fdata-sections', '-Wl,--gc-sections')

    Invoke-Case 'baro_temp' @(
        (Join-Path $Here 'test_baro_temp_bdt.c'),
        (Join-Path $Diagnostics 'BaroTempBdt.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DBARO_BDT_HOST_TEST=1',
        '-DCLOCK_SYS_CLOCK_HZ=24000000', '-fpack-struct')

    Invoke-Case 'baro_rate_8hz' @(
        (Join-Path $Here 'test_baro_rate.c'),
        (Join-Path $Measurement 'BaroMeasure.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DTEST_EXPECTED_HZ=8', '-DC_BARO_SAMPLE_HZ=8')

    Invoke-Case 'baro_rate_diag_8hz' @(
        (Join-Path $Here 'test_baro_rate_diag.c'),
        (Join-Path $Diagnostics 'BaroRateDiag.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DC_BARO_RATE_DIAG=1',
        '-DC_FLIGHT_CONTROL_EN=1', '-DC_FLIGHT_BARO_EN=1',
        '-DC_BARO_SAMPLE_HZ=8', '-DCLOCK_SYS_CLOCK_HZ=24000000')

    Invoke-Case 'baro64_est' @(
        (Join-Path $Here 'test_baro64_est.c'),
        (Join-Path $Diagnostics 'Baro64Est.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DC_BARO64_EST_DIAG=1',
        '-DC_BARO_RATE_DIAG=1', '-DC_FLIGHT_CONTROL_EN=1',
        '-DC_FLIGHT_BARO_EN=1', '-DC_BARO_SAMPLE_HZ=64',
        '-DCLOCK_SYS_CLOCK_HZ=24000000')

    Invoke-Case 'baro_motor_diag' @(
        (Join-Path $Here 'test_baro_motor_diag.c'),
        (Join-Path $Diagnostics 'BaroMotorDiag.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_FLIGHT_CONTROL_EN=1', '-DC_FLIGHT_BARO_EN=1',
        '-DC_BARO_RATE_DIAG=1', '-DC_BARO64_EST_DIAG=1',
        '-DC_BARO64_MOTOR_DIAG=1', '-DC_BARO_SAMPLE_HZ=64',
        '-DFLIGHT_TUNING_GROUP=1', '-fpack-struct')

    # BHL64 交付包仍使用 25036/39182/51118；工作区 BHL64 调参改动
    # 保留，不作为本包回归的判据。BHL200 用新系数单独回归。
    Invoke-Case 'baro64_bhl' @(
        (Join-Path $Here 'test_baro64_bhl.c'),
        (Join-Path $Diagnostics 'BaroBhlDiag.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_FLIGHT_CONTROL_EN=1', '-DC_FLIGHT_BARO_EN=1',
        '-DC_BARO64_EST_DIAG=1', '-DC_BARO64_BHL_DIAG=1',
        '-DC_BARO_SAMPLE_HZ=64', '-DFLIGHT_TUNING_GROUP=1',
        '-DC_BARO64_BHL_ALPHA5_Q16=25036',
        '-DC_BARO64_BHL_ALPHA10_Q16=39182',
        '-DC_BARO64_BHL_ALPHA20_Q16=51118',
        '-fpack-struct')

    Invoke-Case 'baro64_bhl200' @(
        (Join-Path $Here 'test_baro64_bhl200.c'),
        (Join-Path $Diagnostics 'BaroBhlDiag.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_FLIGHT_CONTROL_EN=1', '-DC_FLIGHT_BARO_EN=1',
        '-DC_BARO64_EST_DIAG=1', '-DC_BARO64_BHL200_DIAG=1',
        '-DC_BARO_SAMPLE_HZ=64', '-DC_BARO_OSR=8',
        '-DFLIGHT_TUNING_GROUP=1', '-fpack-struct')

    # 同一份固件只维护一份垂速；三档高度各跑一遍，每遍重新初始化。
    Invoke-Case 'baro64_bhl200_ch1' @(
        (Join-Path $Here 'test_baro64_bhl200.c'),
        (Join-Path $Diagnostics 'BaroBhlDiag.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_FLIGHT_CONTROL_EN=1', '-DC_FLIGHT_BARO_EN=1',
        '-DC_BARO64_EST_DIAG=1', '-DC_BARO64_BHL200_DIAG=1',
        '-DC_BARO64_BHL200_VZ_HEIGHT_CH=1',
        '-DC_BARO_SAMPLE_HZ=64', '-DC_BARO_OSR=8',
        '-DFLIGHT_TUNING_GROUP=1', '-fpack-struct')

    Invoke-Case 'baro64_bhl200_ch2' @(
        (Join-Path $Here 'test_baro64_bhl200.c'),
        (Join-Path $Diagnostics 'BaroBhlDiag.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_FLIGHT_CONTROL_EN=1', '-DC_FLIGHT_BARO_EN=1',
        '-DC_BARO64_EST_DIAG=1', '-DC_BARO64_BHL200_DIAG=1',
        '-DC_BARO64_BHL200_VZ_HEIGHT_CH=2',
        '-DC_BARO_SAMPLE_HZ=64', '-DC_BARO_OSR=8',
        '-DFLIGHT_TUNING_GROUP=1', '-fpack-struct')

    $fcFlags = @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_BARO64_K3_CAND=1', '-DC_FLIGHT_CONTROL_EN=1',
        '-DC_FLIGHT_BARO_EN=1', '-DC_BARO_SAMPLE_HZ=64',
        '-DFLIGHT_TUNING_GROUP=1', '-fpack-struct')
    $fcSources = @(
        (Join-Path $Here 'test_baro64_fc.c'),
        (Join-Path $Diagnostics 'Baro64Est.c')
    )
    Invoke-Case 'baro64_fc_default' $fcSources $fcFlags
    Invoke-Case 'baro64_fc_height' $fcSources ($fcFlags + @(
        '-DTEST_FC_HEIGHT_FAST', '-DC_BARO64_K3_HEIGHT_FC_HZ=0.1061033f'))
    Invoke-Case 'baro64_fc_vz' $fcSources ($fcFlags + @(
        '-DTEST_FC_VZ_FAST', '-DC_BARO64_VZ_FC_HZ=0.1591549f'))

    Invoke-Case 'baro_rate_4hz' @(
        (Join-Path $Here 'test_baro_rate.c'),
        (Join-Path $Measurement 'BaroMeasure.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DTEST_EXPECTED_HZ=4', '-DC_BARO_SAMPLE_HZ=4')

    Invoke-Case 'baro_fixed_diag' @(
        (Join-Path $Here 'test_baro_fixed_bdt.c'),
        (Join-Path $Diagnostics 'BaroFixedBdt.c'),
        (Join-Path $Measurement 'BaroFixed.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DBARO_BDT_HOST_TEST=1',
        '-DCLOCK_SYS_CLOCK_HZ=24000000', '-fpack-struct',
        '-ffunction-sections', '-fdata-sections', '-Wl,--gc-sections')

    Invoke-Case 'baro_fixed_actual' @(
        (Join-Path $Here 'test_baro_fixed_v4.c'),
        (Join-Path $Measurement 'BaroFixed.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000', '-fpack-struct')

    Invoke-Case 'baro_measure' @(
        (Join-Path $Here 'test_baro_measure.c'),
        (Join-Path $Measurement 'BaroMeasure.c'),
        (Join-Path $Measurement 'BaroFixed.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000', '-fpack-struct')

    Invoke-Case 'baro_cfg' @(
        (Join-Path $Here 'test_baro_cfg.c'),
        (Join-Path $Measurement 'BaroMeasure.c'),
        (Join-Path $Measurement 'BaroFixed.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DC_BARO_CFG_HOST_TEST=1',
        '-DC_BARO_RATE_DIAG=1', '-DC_FLIGHT_CONTROL_EN=1',
        '-DC_FLIGHT_BARO_EN=1', '-DC_BARO_SAMPLE_HZ=64',
        '-DFLIGHT_TUNING_GROUP=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-fpack-struct')

    Invoke-Case 'baro64_q16' @(
        (Join-Path $Here 'test_baro64_q16.c'),
        (Join-Path $Diagnostics 'Baro64Est.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DC_BARO64_EST_DIAG=1',
        '-DC_BARO_RATE_DIAG=1', '-DC_FLIGHT_CONTROL_EN=1',
        '-DC_FLIGHT_BARO_EN=1', '-DC_BARO_SAMPLE_HZ=64',
        '-DCLOCK_SYS_CLOCK_HZ=24000000')

    Invoke-Case 'baro64_b6_overflow' @(
        (Join-Path $Here 'test_baro64_b6_overflow.c'),
        (Join-Path $Diagnostics 'Baro64Est.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DC_BARO64_EST_DIAG=1',
        '-DC_BARO_RATE_DIAG=1', '-DC_FLIGHT_CONTROL_EN=1',
        '-DC_FLIGHT_BARO_EN=1', '-DC_BARO_SAMPLE_HZ=64',
        '-DCLOCK_SYS_CLOCK_HZ=24000000')

    Invoke-Case 'k3_hold' @(
        (Join-Path $Here 'test_k3_hold.c'),
        (Join-Path $Control 'K3Hold.c'),
        (Join-Path $Control 'MotorMixer.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_BARO64_K3_CAND=1', '-DC_FLIGHT_CONTROL_EN=1',
        '-DC_FLIGHT_BARO_EN=1', '-DC_BARO_SAMPLE_HZ=64',
        '-DFLIGHT_TUNING_GROUP=1', '-fpack-struct')

    Invoke-Case 'baro64_k3_step' @(
        (Join-Path $Here 'test_baro64_k3_step.c'),
        (Join-Path $Diagnostics 'Baro64Est.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_BARO64_K3_CAND=1', '-DC_FLIGHT_CONTROL_EN=1',
        '-DC_FLIGHT_BARO_EN=1', '-DC_BARO_SAMPLE_HZ=64',
        '-DFLIGHT_TUNING_GROUP=1', '-fpack-struct')

    Invoke-Case 'baro64_k3_flow' @(
        (Join-Path $Here 'test_baro64_k3_flow.c'),
        (Join-Path $Flight 'FlightLoop.c'),
        (Join-Path $App 'RcInput.c'),
        (Join-Path $Flight 'FlightSafety.c'),
        (Join-Path $Control 'MotorMixer.c'),
        (Join-Path $Diagnostics 'Baro64Est.c'),
        (Join-Path $Control 'K3Hold.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_BARO64_K3_CAND=1', '-DC_FLIGHT_CONTROL_EN=1',
        '-DC_FLIGHT_BARO_EN=1', '-DC_BARO_SAMPLE_HZ=64',
        '-DFLIGHT_TUNING_GROUP=1', '-DFLIGHT_K3_TEST=1', '-fpack-struct')

    Invoke-Case 'k3_cascade' @(
        (Join-Path $Here 'test_k3_cascade.c'),
        (Join-Path $Control 'K3Hold.c'),
        (Join-Path $Control 'MotorMixer.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_BARO64_K3_CASCADE=1', '-DC_FLIGHT_CONTROL_EN=1',
        '-DC_FLIGHT_BARO_EN=1', '-DC_BARO_SAMPLE_HZ=64',
        '-DFLIGHT_TUNING_GROUP=1', '-fpack-struct')

    Invoke-Case 'baro64_k3_cascade_flow' @(
        (Join-Path $Here 'test_baro64_k3_flow.c'),
        (Join-Path $Flight 'FlightLoop.c'),
        (Join-Path $App 'RcInput.c'),
        (Join-Path $Flight 'FlightSafety.c'),
        (Join-Path $Control 'MotorMixer.c'),
        (Join-Path $Diagnostics 'Baro64Est.c'),
        (Join-Path $Control 'K3Hold.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_BARO64_K3_CASCADE=1', '-DC_FLIGHT_CONTROL_EN=1',
        '-DC_FLIGHT_BARO_EN=1', '-DC_BARO_SAMPLE_HZ=64',
        '-DFLIGHT_TUNING_GROUP=1', '-DFLIGHT_K3_TEST=1', '-fpack-struct')

    Invoke-Case 'k3_hover166' @(
        (Join-Path $Here 'test_k3_hover166.c'),
        (Join-Path $Control 'K3Hold.c'),
        (Join-Path $Control 'MotorMixer.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_BARO64_K3_CASCADE_HOVER166=1', '-DC_FLIGHT_CONTROL_EN=1',
        '-DC_FLIGHT_BARO_EN=1', '-DC_BARO_SAMPLE_HZ=64',
        '-DFLIGHT_TUNING_GROUP=1', '-fpack-struct')

    Invoke-Case 'baro64_k3_hover166_flow' @(
        (Join-Path $Here 'test_baro64_k3_flow.c'),
        (Join-Path $Flight 'FlightLoop.c'),
        (Join-Path $App 'RcInput.c'),
        (Join-Path $Flight 'FlightSafety.c'),
        (Join-Path $Control 'MotorMixer.c'),
        (Join-Path $Diagnostics 'Baro64Est.c'),
        (Join-Path $Control 'K3Hold.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_BARO64_K3_CASCADE_HOVER166=1', '-DC_FLIGHT_CONTROL_EN=1',
        '-DC_FLIGHT_BARO_EN=1', '-DC_BARO_SAMPLE_HZ=64',
        '-DFLIGHT_TUNING_GROUP=1', '-DFLIGHT_K3_TEST=1', '-fpack-struct')

    Invoke-Case 'baro_altitude' @(
        (Join-Path $Here 'test_baro_altitude.c'),
        (Join-Path $Estimation 'BaroAltitude.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000', '-fpack-struct')

    Invoke-Case 'vertical_accel' @(
        (Join-Path $Here 'test_vertical_accel.c'),
        (Join-Path $Estimation 'VerticalAccel.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000', '-fpack-struct')

    Invoke-Case 'vertical_filter' @(
        (Join-Path $Here 'test_vertical_filter.c'),
        (Join-Path $Estimation 'VerticalFilter.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000', '-fpack-struct')

    Invoke-Case 'k3_baro' @(
        (Join-Path $Here 'test_k3_baro.c'),
        (Join-Path $Estimation 'K3Baro.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000', '-DC_K3_DIAG=1', '-fpack-struct')

    Invoke-Case 'two_stage' @(
        (Join-Path $Here 'test_two_stage.c'),
        (Join-Path $Estimation 'TwoStage.c'),
        (Join-Path $Estimation 'K3Baro.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000', '-DC_K3_DIAG=1',
        '-DC_TWO_STAGE_DIAG=1', '-DC_TWO_STAGE_AZ_DIV=1', '-fpack-struct')

    Invoke-Case 'vf_log_policy' @(
        (Join-Path $Here 'test_vf_log_policy.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000')

    Invoke-Case 'az_diag' @(
        (Join-Path $Here 'test_az_diag.c'),
        (Join-Path $Diagnostics 'AzDiag.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000')

    Invoke-Case 'alt_handover' @(
        (Join-Path $Here 'test_alt_handover.c'),
        (Join-Path $Control 'AltHold.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_FLIGHT_BARO_EN=1', '-fpack-struct')

    Invoke-Case 'alt_chain' @(
        (Join-Path $Here 'test_alt_chain.c'),
        (Join-Path $Control 'AltHold.c'),
        (Join-Path $Diagnostics 'AzDiag.c'),
        (Join-Path $Estimation 'BaroAltitude.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_FLIGHT_BARO_EN=1', '-fpack-struct')

    Invoke-Case 'pwm_ticks' @(
        (Join-Path $Here 'test_pwm_ticks.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000')

    Invoke-Case 'baro_drift' @(
        (Join-Path $Here 'test_baro_bdt.c'),
        (Join-Path $Diagnostics 'BaroBdt.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DBARO_BDT_HOST_TEST=1',
        '-DBARO_BDT_SAMPLE_MS=500', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-fpack-struct')

    $startupSources = @(
        (Join-Path $Here 'test_flight_startup.c'),
        (Join-Path $Flight 'FlightLoop.c'),
        (Join-Path $Estimation 'AttitudeEstimate.c'),
        (Join-Path $Measurement 'ImuMeasure.c'),
        (Join-Path $App 'RcInput.c'),
        (Join-Path $Flight 'FlightSafety.c'),
        (Join-Path $Control 'AltHold.c'),
        (Join-Path $Diagnostics 'AzDiag.c'),
        (Join-Path $Control 'MotorMixer.c'),
        (Join-Path $Control 'AttitudeControl.c'),
        (Join-Path $Control 'RateControl.c'),
        (Join-Path $Estimation 'UserEuler.c'),
        (Join-Path $Diagnostics 'GroundDiag.c')
    )
    $startupFlags = @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_GROUND_UART_DIAG=1', '-DFLIGHT_STARTUP_TEST=1', '-fpack-struct')
    Invoke-Case 'flight_startup_ground' $startupSources $startupFlags
    Invoke-Case 'flight_startup_missing_baro' ($startupSources + @(
        (Join-Path $Here 'test_baro_measure.c'),
        (Join-Path $Measurement 'BaroMeasure.c'),
        (Join-Path $Measurement 'BaroFixed.c')
    )) ($startupFlags + @('-DC_FLIGHT_BARO_EN=1', '-DBARO_MEASURE_FLIGHT_REPLAY=1'))




    $env:PYTHONIOENCODING = 'utf-8'
    foreach ($test in @('test_baro_export.py', 'test_baro_fixed_v4_export.py',
            'test_package_bin.py', 'test_baro_raw_monitor.py',
            'test_baro_comp_monitor.py', 'test_baro_rate_monitor.py',
            'test_baro64_ui.py', 'test_height_est_monitor.py',
            'test_baro_motor_diag_monitor.py',
            'test_baro_bhl_monitor.py',
            'test_replay_k3_motor.py')) {
        python (Join-Path $Here $test)
        if ($LASTEXITCODE -ne 0) { throw ($test + ' failed') }
    }
    $fmtExe = Join-Path $Tmp 'vf_log_format.exe'
    & $Gcc @('-std=c99', '-O2', '-DFLIGHT_HOST_TEST=1',
        '-DCLOCK_SYS_CLOCK_HZ=24000000', "-I$Common", "-I$Flight",
        "-I$Diagnostics", "-I$Estimation", "-I$Measurement", "-I$Board",
        (Join-Path $Here 'test_vf_log_format.c'),
        (Join-Path $Diagnostics 'VfLogFormat.c'), '-o', $fmtExe)
    if ($LASTEXITCODE -ne 0) { throw 'vf_log_format compile failed' }
    python (Join-Path $Here 'test_vf_log_format.py') $fmtExe
    if ($LASTEXITCODE -ne 0) { throw 'vf_log_format python failed' }

    Write-Host 'RESULT OK'
}
finally {
    Pop-Location
    Remove-Item $Tmp -Recurse -Force -ErrorAction SilentlyContinue
}
