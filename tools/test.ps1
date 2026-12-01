param([string]$Compiler = 'C:/mingw64/bin/gcc.exe')
$ErrorActionPreference = 'Stop'
$projectDir = Split-Path -Parent $PSScriptRoot
$buildDir = Join-Path $projectDir '.build'
New-Item -ItemType Directory -Path $buildDir -Force | Out-Null
function Invoke-CarTest([int]$TrimPercent, [string]$Scenario) {
    $name = if ($Scenario) { "car_test_$Scenario" } else { "car_test" }
    $executable = Join-Path $buildDir "$name.exe"
    & $Compiler '-std=c11' '-Wall' '-Wextra' '-Werror' "-DCAR_STRAIGHT_TRIM_PERCENT=$TrimPercent" `
        "-I$projectDir" "-I$projectDir/tests" "$projectDir/tests/car_test.c" "$projectDir/car.c" `
        "$projectDir/pid.c" "$projectDir/line_sensor.c" '-lm' '-o' $executable
    if ($LASTEXITCODE -ne 0) { throw "$name compilation failed" }
    if ($Scenario) {
        Write-Output "M4 $Scenario trim=$TrimPercent%"
        & $executable $Scenario
    } else {
        & $executable
    }
    if ($LASTEXITCODE -ne 0) { throw "$name failed" }
}

& {
    Invoke-CarTest 0
    Invoke-CarTest -4 'left-slow'
    Invoke-CarTest 4 'right-slow'
} | Tee-Object -FilePath "$buildDir/basic-tests.log"
