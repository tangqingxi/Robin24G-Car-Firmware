# 关键回归：机载飞控基线、气压估计/遥测、姿态与 IMU 校准、交付校验。
# 运行：powershell -ExecutionPolicy Bypass -File tools\regression\run_key_regression.ps1
$ErrorActionPreference = 'Stop'
$Here = Split-Path -Parent $MyInvocation.MyCommand.Path
$Root = Resolve-Path (Join-Path $Here '..\..')
$Car = Join-Path $Root 'telink_b85m_platform_src1015\demo\vendor\Robin_24G_Car'
$Flight = Join-Path $Car 'flight'
$Measurement = Join-Path $Flight 'measurement'
$Estimation = Join-Path $Flight 'estimation'
$Control = Join-Path $Flight 'control'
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
          "-I$Estimation", "-I$Control", "-I$App", "-I$Board", "-I$Boot", "-I$Drv") + $Sources + @('-o', $exe, '-lm')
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
        (Join-Path $Control 'RateTorque.c'),
        (Join-Path $Estimation 'AttitudeEstimate.c'),
        (Join-Path $Measurement 'ImuMeasure.c'),
        (Join-Path $App 'RcInput.c'),
        (Join-Path $Flight 'FlightSafety.c'),
        (Join-Path $Control 'MotorMixer.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DFLIGHT_ORDER_TEST=1', '-fpack-struct')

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

    Invoke-Case 'baro_measure' @(
        (Join-Path $Here 'test_baro_measure.c'),
        (Join-Path $Measurement 'BaroMeasure.c'),
        (Join-Path $Measurement 'BaroFixed.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_BARO_SAMPLE_HZ=4', '-DC_BARO_OSR=8', '-fpack-struct')

    Invoke-Case 'baro_cfg' @(
        (Join-Path $Here 'test_baro_cfg.c'),
        (Join-Path $Measurement 'BaroMeasure.c'),
        (Join-Path $Measurement 'BaroFixed.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DC_BARO_CFG_HOST_TEST=1',
        '-DC_FLIGHT_CONTROL_EN=1', '-DC_FLIGHT_BARO_EN=1',
        '-DC_BARO_SAMPLE_HZ=64', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-fpack-struct')

    Invoke-Case 'baro_rate_64' @(
        (Join-Path $Here 'test_baro_rate.c'),
        (Join-Path $Measurement 'BaroMeasure.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DTEST_EXPECTED_HZ=64', '-DC_BARO_SAMPLE_HZ=64')

    Invoke-Case 'baro_fixed_actual' @(
        (Join-Path $Here 'test_baro_fixed_v4.c'),
        (Join-Path $Measurement 'BaroFixed.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000', '-fpack-struct')

    Invoke-Case 'baro_vertical_estimate' @(
        (Join-Path $Here 'test_baro_vertical_estimate.c'),
        (Join-Path $Estimation 'BaroVerticalEstimate.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_FLIGHT_CONTROL_EN=1', '-DC_FLIGHT_BARO_EN=1',
        '-DC_BARO_SAMPLE_HZ=64', '-DC_BARO_OSR=8', '-fpack-struct')

    Invoke-Case 'vertical_control' @(
        (Join-Path $Here 'test_vertical_control.c'),
        (Join-Path $Control 'VerticalControl.c'),
        (Join-Path $Control 'MotorMixer.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_FLIGHT_CONTROL_EN=1', '-DC_FLIGHT_BARO_EN=1',
        '-DC_BARO_SAMPLE_HZ=64', '-DC_BARO_OSR=8', '-fpack-struct')

    Invoke-Case 'vertical_flow' @(
        (Join-Path $Here 'test_vertical_flow.c'),
        (Join-Path $Flight 'FlightLoop.c'),
        (Join-Path $Control 'RateTorque.c'),
        (Join-Path $App 'RcInput.c'),
        (Join-Path $Flight 'FlightSafety.c'),
        (Join-Path $Control 'MotorMixer.c'),
        (Join-Path $Control 'VerticalControl.c'),
        (Join-Path $Estimation 'BaroVerticalEstimate.c'),
        (Join-Path $Measurement 'BaroHb.c'),
        (Join-Path $Measurement 'BaroPwmLinearComp.c'),
        (Join-Path $Measurement 'BaroTelemetry.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_FLIGHT_CONTROL_EN=1', '-DC_FLIGHT_BARO_EN=1',
        '-DC_BARO_SAMPLE_HZ=64', '-DC_BARO_OSR=8',
        '-DFLIGHT_VERTICAL_TEST=1', '-fpack-struct')

    Invoke-Case 'baro_pwm_measure' @(
        (Join-Path $Here 'test_baro_pwm_measure.c'),
        (Join-Path $Measurement 'BaroPwmMeasure.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_FLIGHT_CONTROL_EN=1', '-DC_FLIGHT_BARO_EN=1',
        '-DC_BARO_SAMPLE_HZ=64', '-DC_BARO_OSR=8',
        '-DC_BARO_PWM_MEASURE=1', '-fpack-struct')

    Invoke-Case 'baro_pwm_measure_flow' @(
        (Join-Path $Here 'test_baro_pwm_measure_flow.c'),
        (Join-Path $Flight 'FlightLoop.c'),
        (Join-Path $Control 'RateTorque.c'),
        (Join-Path $App 'RcInput.c'),
        (Join-Path $Flight 'FlightSafety.c'),
        (Join-Path $Control 'MotorMixer.c'),
        (Join-Path $Control 'VerticalControl.c'),
        (Join-Path $Estimation 'BaroVerticalEstimate.c'),
        (Join-Path $Measurement 'BaroHb.c'),
        (Join-Path $Measurement 'BaroPwmLinearComp.c'),
        (Join-Path $Measurement 'BaroTelemetry.c'),
        (Join-Path $Measurement 'BaroPwmMeasure.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_FLIGHT_CONTROL_EN=1', '-DC_FLIGHT_BARO_EN=1',
        '-DC_BARO_SAMPLE_HZ=64', '-DC_BARO_OSR=8',
        '-DC_BARO_PWM_MEASURE=1', '-fpack-struct')

    Invoke-Case 'baro_pwm_linear_comp_on' @(
        (Join-Path $Here 'test_baro_pwm_linear_comp.c'),
        (Join-Path $Measurement 'BaroPwmLinearComp.c'),
        (Join-Path $Measurement 'BaroHb.c'),
        (Join-Path $Estimation 'BaroVerticalEstimate.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_FLIGHT_CONTROL_EN=1', '-DC_FLIGHT_BARO_EN=1',
        '-DC_BARO_SAMPLE_HZ=64', '-DC_BARO_OSR=8',
        '-DC_BARO_PWM_LINEAR_COMP=1', '-fpack-struct')

    Invoke-Case 'baro_pwm_linear_comp_off' @(
        (Join-Path $Here 'test_baro_pwm_linear_comp.c'),
        (Join-Path $Measurement 'BaroPwmLinearComp.c'),
        (Join-Path $Measurement 'BaroHb.c'),
        (Join-Path $Estimation 'BaroVerticalEstimate.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_FLIGHT_CONTROL_EN=1', '-DC_FLIGHT_BARO_EN=1',
        '-DC_BARO_SAMPLE_HZ=64', '-DC_BARO_OSR=8',
        '-DC_BARO_PWM_LINEAR_COMP=0', '-fpack-struct')

    Invoke-Case 'baro_pwm_linear_comp_flow' @(
        (Join-Path $Here 'test_baro_pwm_measure_flow.c'),
        (Join-Path $Flight 'FlightLoop.c'),
        (Join-Path $Control 'RateTorque.c'),
        (Join-Path $App 'RcInput.c'),
        (Join-Path $Flight 'FlightSafety.c'),
        (Join-Path $Control 'MotorMixer.c'),
        (Join-Path $Control 'VerticalControl.c'),
        (Join-Path $Estimation 'BaroVerticalEstimate.c'),
        (Join-Path $Measurement 'BaroHb.c'),
        (Join-Path $Measurement 'BaroPwmLinearComp.c'),
        (Join-Path $Measurement 'BaroTelemetry.c'),
        (Join-Path $Measurement 'BaroPwmMeasure.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_FLIGHT_CONTROL_EN=1', '-DC_FLIGHT_BARO_EN=1',
        '-DC_BARO_SAMPLE_HZ=64', '-DC_BARO_OSR=8',
        '-DC_BARO_PWM_MEASURE=1', '-DC_BARO_PWM_LINEAR_COMP=1',
        '-fpack-struct')

    Invoke-Case 'rate_torque' @(
        (Join-Path $Here 'test_rate_torque.c'),
        (Join-Path $Control 'RateTorque.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_FLIGHT_CONTROL_EN=1', '-DC_FLIGHT_BARO_EN=1',
        '-DC_BARO_SAMPLE_HZ=64', '-DC_BARO_OSR=8', '-fpack-struct')

    Invoke-Case 'rate_torque_missing_inertia' @(
        (Join-Path $Here 'test_rate_torque.c'),
        (Join-Path $Control 'RateTorque.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_FLIGHT_CONTROL_EN=1', '-DC_FLIGHT_BARO_EN=1',
        '-DC_BARO_SAMPLE_HZ=64', '-DC_BARO_OSR=8',
        '-DMODEL_INERTIA_ROLL_Q20=0', '-DMODEL_INERTIA_PITCH_Q20=0',
        '-DMODEL_INERTIA_YAW_Q20=0', '-fpack-struct')

    Invoke-Case 'rate_torque_inertia_override' @(
        (Join-Path $Here 'test_rate_torque.c'),
        (Join-Path $Control 'RateTorque.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_FLIGHT_CONTROL_EN=1', '-DC_FLIGHT_BARO_EN=1',
        '-DC_BARO_SAMPLE_HZ=64', '-DC_BARO_OSR=8',
        '-DMODEL_INERTIA_ROLL_Q20=74', '-fpack-struct')

    Invoke-Case 'model_default' @(
        (Join-Path $Here 'test_model.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-fpack-struct')

    Invoke-Case 'model_override' @(
        (Join-Path $Here 'test_model.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DMODEL_MASS_MG=50000', '-DMODEL_HOVER_PWM=200', '-fpack-struct')

    Invoke-Case 'mixer_model' @(
        (Join-Path $Here 'test_mixer_model.c'),
        (Join-Path $Control 'MotorMixer.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-fpack-struct')

    Invoke-Case 'rate_torque_flow' @(
        (Join-Path $Here 'test_rate_torque_flow.c'),
        (Join-Path $Flight 'FlightLoop.c'),
        (Join-Path $Control 'RateTorque.c'),
        (Join-Path $App 'RcInput.c'),
        (Join-Path $Flight 'FlightSafety.c'),
        (Join-Path $Control 'MotorMixer.c'),
        (Join-Path $Control 'RateControl.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_FLIGHT_CONTROL_EN=1', '-fpack-struct')

    $startupSources = @(
        (Join-Path $Here 'test_flight_startup.c'),
        (Join-Path $Flight 'FlightLoop.c'),
        (Join-Path $Control 'RateTorque.c'),
        (Join-Path $Estimation 'AttitudeEstimate.c'),
        (Join-Path $Measurement 'ImuMeasure.c'),
        (Join-Path $App 'RcInput.c'),
        (Join-Path $Flight 'FlightSafety.c'),
        (Join-Path $Control 'MotorMixer.c'),
        (Join-Path $Control 'AttitudeControl.c'),
        (Join-Path $Control 'RateControl.c'),
        (Join-Path $Estimation 'UserEuler.c')
    )
    $startupFlags = @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DFLIGHT_STARTUP_TEST=1', '-fpack-struct')
    Invoke-Case 'flight_startup_ground' $startupSources $startupFlags
    Invoke-Case 'flight_startup_missing_baro' ($startupSources + @(
        (Join-Path $Here 'test_baro_measure.c'),
        (Join-Path $Measurement 'BaroMeasure.c'),
        (Join-Path $Measurement 'BaroFixed.c'),
        (Join-Path $Measurement 'BaroHb.c'),
        (Join-Path $Measurement 'BaroPwmLinearComp.c'),
        (Join-Path $Measurement 'BaroTelemetry.c'),
        (Join-Path $Estimation 'BaroVerticalEstimate.c'),
        (Join-Path $Control 'VerticalControl.c')
    )) ($startupFlags + @('-DC_FLIGHT_BARO_EN=1', '-DC_BARO_SAMPLE_HZ=64',
        '-DC_BARO_OSR=8', '-DBARO_MEASURE_FLIGHT_REPLAY=1'))

    $env:PYTHONIOENCODING = 'utf-8'
    foreach ($test in @('test_baro_export.py', 'test_baro_fixed_v4_export.py',
            'test_package_bin.py', 'test_baro64_ui.py',
            'test_baro_comp_entry.py')) {
        python (Join-Path $Here $test)
        if ($LASTEXITCODE -ne 0) { throw ($test + ' failed') }
    }

    Write-Host 'RESULT OK'
}
finally {
    Pop-Location
    Remove-Item $Tmp -Recurse -Force -ErrorAction SilentlyContinue
}
