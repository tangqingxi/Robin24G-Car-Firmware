# 关键回归：feat/next 采样、估计、遥控、安全、分配器和交付校验。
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
    python (Join-Path $Root 'tools\gen_manual_setpoint.py') `
        --flight-tuning (Join-Path $Flight 'FlightTuning.h') `
        --model (Join-Path $Flight 'model.h') `
        --out (Join-Path $Flight 'ManualSetpointTuning.h')
    if ($LASTEXITCODE -ne 0) { throw 'gen_manual_setpoint failed' }
    python (Join-Path $Root 'tools\gen_altitude_control.py') `
        --flight-tuning (Join-Path $Flight 'FlightTuning.h') `
        --out (Join-Path $Control 'AltitudeMcPosControlTuning.h')
    if ($LASTEXITCODE -ne 0) { throw 'gen_altitude_control failed' }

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
        (Join-Path $Flight 'ManualSetpoint.c'),
        (Join-Path $Control 'Altitude_mc_pos_control.c'),
        (Join-Path $Control 'MotorMixer.c'),
        (Join-Path $Measurement 'AttitudeTelemetry.c'),
        (Join-Path $Estimation 'AttitudeEstimate.c'),
        (Join-Path $Measurement 'ImuMeasure.c'),
        (Join-Path $App 'RcInput.c'),
        (Join-Path $Flight 'FlightSafety.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DFLIGHT_ORDER_TEST=1', '-fpack-struct')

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

    Invoke-Case 'baro_pwm_linear_comp' @(
        (Join-Path $Here 'test_baro_pwm_linear_comp.c'),
        (Join-Path $Measurement 'BaroPwmLinearComp.c'),
        (Join-Path $Measurement 'BaroHb.c'),
        (Join-Path $Estimation 'BaroVerticalEstimate.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_FLIGHT_CONTROL_EN=1', '-DC_FLIGHT_BARO_EN=1',
        '-DC_BARO_SAMPLE_HZ=64', '-DC_BARO_OSR=8', '-fpack-struct')

    Invoke-Case 'motor_allocator' @(
        (Join-Path $Here 'test_motor_allocator.c'),
        (Join-Path $Control 'MotorMixer.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-fpack-struct')

    Invoke-Case 'model_default' @(
        (Join-Path $Here 'test_model.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-fpack-struct')

    Invoke-Case 'model_override' @(
        (Join-Path $Here 'test_model.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DMODEL_MASS_MG=50000', '-DMODEL_HOVER_PWM=200', '-fpack-struct')

    Invoke-Case 'attitude_kp' @(
        (Join-Path $Here 'test_att_kp.c'),
        (Join-Path $Estimation 'UserEuler.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_ATT_KP_BENCH=1')

    Invoke-Case 'att_kp_bench' @(
        (Join-Path $Here 'test_att_kp_bench.c'),
        (Join-Path $Measurement 'AttitudeKpBench.c'),
        (Join-Path $Estimation 'AttitudeEstimate.c'),
        (Join-Path $Estimation 'UserEuler.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_FLIGHT_CONTROL_EN=1', '-DC_ATT_KP_BENCH=1')

    Invoke-Case 'altitude_mc_pos' @(
        (Join-Path $Here 'test_altitude_mc_pos.c'),
        (Join-Path $Control 'Altitude_mc_pos_control.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_FLIGHT_CONTROL_EN=1', '-fpack-struct')

    Invoke-Case 'altitude_mc_pos_i' @(
        (Join-Path $Here 'test_altitude_mc_pos.c'),
        (Join-Path $Control 'Altitude_mc_pos_control.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_FLIGHT_CONTROL_EN=1', '-DALT_KVI_Q16=655', '-fpack-struct')

    Invoke-Case 'altitude_mc_pos_i_k1' @(
        (Join-Path $Here 'test_altitude_mc_pos.c'),
        (Join-Path $Control 'Altitude_mc_pos_control.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_FLIGHT_CONTROL_EN=1', '-DALT_KVI_Q16=65536', '-fpack-struct')

    Invoke-Case 'altitude_mc_pos_d' @(
        (Join-Path $Here 'test_altitude_mc_pos.c'),
        (Join-Path $Control 'Altitude_mc_pos_control.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_FLIGHT_CONTROL_EN=1', '-DALT_KVD_Q16=6554', '-fpack-struct')

    Invoke-Case 'manual_setpoint' @(
        (Join-Path $Here 'test_manual_setpoint.c'),
        (Join-Path $Flight 'ManualSetpoint.c'),
        (Join-Path $Control 'MotorMixer.c'),
        (Join-Path $Estimation 'UserEuler.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_FLIGHT_CONTROL_EN=1', '-fpack-struct')

    Invoke-Case 'manual_setpoint_max_cfg' @(
        (Join-Path $Here 'test_manual_setpoint.c'),
        (Join-Path $Flight 'ManualSetpoint.c'),
        (Join-Path $Control 'MotorMixer.c'),
        (Join-Path $Estimation 'UserEuler.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_FLIGHT_CONTROL_EN=1', '-DFLIGHT_MAX_TILT_DEG=45.0f',
        '-DMS_TILT_DEG100=4500', '-DMS_ALT_ACC_Q10=10042', '-fpack-struct')

    Invoke-Case 'thrust_alloc' @(
        (Join-Path $Here 'test_thrust_alloc.c'),
        (Join-Path $Control 'MotorMixer.c')
    ) @('-DFLIGHT_HOST_TEST=1', '-DCLOCK_SYS_CLOCK_HZ=24000000',
        '-DC_FLIGHT_CONTROL_EN=1', '-fpack-struct')

    $startupSources = @(
        (Join-Path $Here 'test_flight_startup.c'),
        (Join-Path $Flight 'FlightLoop.c'),
        (Join-Path $Flight 'ManualSetpoint.c'),
        (Join-Path $Control 'Altitude_mc_pos_control.c'),
        (Join-Path $Control 'MotorMixer.c'),
        (Join-Path $Measurement 'AttitudeTelemetry.c'),
        (Join-Path $Estimation 'AttitudeEstimate.c'),
        (Join-Path $Measurement 'ImuMeasure.c'),
        (Join-Path $App 'RcInput.c'),
        (Join-Path $Flight 'FlightSafety.c'),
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
        (Join-Path $Estimation 'BaroVerticalEstimate.c')
    )) ($startupFlags + @('-DC_FLIGHT_BARO_EN=1', '-DC_BARO_SAMPLE_HZ=64',
        '-DC_BARO_OSR=8', '-DBARO_MEASURE_FLIGHT_REPLAY=1'))

    $env:PYTHONIOENCODING = 'utf-8'
    foreach ($test in @('test_baro_export.py', 'test_baro_fixed_v4_export.py',
            'test_package_bin.py', 'test_baro64_ui.py',
            'test_baro_comp_entry.py', 'test_att_kp_parser.py',
            'test_manual_tuning.py', 'test_altitude_tuning.py',
            'test_elf_gate.py')) {
        python (Join-Path $Here $test)
        if ($LASTEXITCODE -ne 0) { throw ($test + ' failed') }
    }

    Write-Host 'RESULT OK'
}
finally {
    Pop-Location
    Remove-Item $Tmp -Recurse -Force -ErrorAction SilentlyContinue
}
