$ErrorActionPreference = 'Stop'
$testRoot = $PSScriptRoot
$projectRoot = Split-Path (Split-Path $testRoot -Parent) -Parent
$compiler = 'D:\mingw64\bin\gcc.exe'
if (-not (Test-Path -LiteralPath $compiler)) {
    $compiler = (Get-Command gcc -ErrorAction Stop).Source
}
$compilerDirectory = Split-Path $compiler -Parent
$env:TEMP = $testRoot
$env:TMP = $testRoot
$env:Path = $compilerDirectory + ';' + $env:Path
$flags = @('-B', ($compilerDirectory.Replace('\', '/') + '/'), '-std=gnu99', '-O2', '-flto=1', '-flto-partition=one', '-fwhole-program', '-fmax-errors=5', '-DSTM32F10X_MD', '-DUSE_STDPERIPH_DRIVER')
foreach ($directory in @('Hardware', 'Start', 'Library', 'User', 'System')) {
    $flags += '-I'
    $flags += Join-Path $projectRoot $directory
}
$testNames = @('test_sensor_turn', 'test_sensor_turn_stable', 'test_random_sensor_guidance', 'test_m1_dynamics', 'test_m1_speed_model', 'test_m1_recognition', 'test_fold_corner', 'test_line_hugging', 'test_four_side', 'test_stable_ring', 'test_mode_profiles', 'test_car_menu_modes', 'test_ring_yaw_gate', 'test_exit_transition', 'test_dynamic_tracking', 'test_ring_model', 'test_speed_transition', 'test_turn_parameter_migration', 'turn_new_test_parameter_menu', 'turn_test_new_routes', 'turn_test_new_motion')
foreach ($testName in $testNames) {
    $source = Join-Path $testRoot ($testName + '.c')
    $executable = Join-Path $testRoot ($testName + '.exe')
    $sources = @($source, (Join-Path $projectRoot 'Hardware/TrackProfile.c'), (Join-Path $projectRoot 'Hardware/TrackSensors.c'))
    if ($testName -in @('test_sensor_turn', 'test_random_sensor_guidance', 'test_m1_speed_model', 'test_m1_recognition', 'test_fold_corner', 'test_line_hugging', 'test_four_side', 'test_ring_yaw_gate', 'test_exit_transition', 'test_dynamic_tracking', 'test_ring_model', 'test_speed_transition', 'turn_test_new_routes', 'test_mode_profiles', 'test_car_menu_modes')) {
        $sources += Join-Path $projectRoot 'Hardware/StableTrack.c'
    }
    & $compiler @flags @sources -lm -o $executable
    if ($LASTEXITCODE -ne 0) { throw "Compilation failed: $testName" }
    & $executable
    if ($LASTEXITCODE -ne 0) { throw "Test failed: $testName" }
}
