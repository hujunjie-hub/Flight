<#
    Builds and runs the M3 replay/journal, observation bridge and CR covariance
    decimation Host tests, the replay-admission span bound test (production and
    bench profiles), plus the Cortex-M7 compile check.
    Logs go to build/validation/b_replay_fdir/.  Each Host test is a separate
    executable so a failure names the exact CR validation item (M3-COV-DEC-01/02
    /03) instead of hiding it in one binary.
#>

[CmdletBinding()]
param(
    [string]$Gxx = 'D:\STM32CubeCLT\mingw64\bin\g++.exe',
    [string]$ArmGxx = 'D:\STM32CubeCLT\GNU-tools-for-STM32\bin\arm-none-eabi-g++.exe',
    [string]$OutDir = ''
)

$ErrorActionPreference = 'Stop'
$scriptDir = $PSScriptRoot
$layoutRoot = Get-Item -LiteralPath $PSScriptRoot
while (-not (Test-Path -LiteralPath (Join-Path $layoutRoot.FullName 'SConstruct'))) {
  if ($null -eq $layoutRoot.Parent) { throw 'Flight root not found' }
  $layoutRoot = $layoutRoot.Parent
}
$repoRoot = $layoutRoot.FullName
$m3Dir = Join-Path $repoRoot 'middleware\model\ins'
$pkg = Join-Path $m3Dir 'kf_gins'

if ([string]::IsNullOrWhiteSpace($OutDir)) {
    $OutDir = Join-Path $repoRoot 'build\validation\b_replay_fdir'
}
New-Item -ItemType Directory -Force -Path $OutDir | Out-Null
$work = Join-Path $OutDir 'obj'
New-Item -ItemType Directory -Force -Path $work | Out-Null

$coreSources = @(
    (Join-Path $pkg 'trimmed_core\src\quad_core.cpp'),
    (Join-Path $pkg 'trimmed_core\src\quad_models.cpp'))
$replaySources = @((Join-Path $pkg 'observation_replay/ins_replay.cpp'))
$contractIncludes = @(
    (Join-Path $repoRoot 'middleware\contracts'),
    (Join-Path $repoRoot 'middleware\contracts\base_types'))
$common = @('-std=c++14', '-fno-exceptions', '-fno-rtti', '-O2', '-Wall', '-Wextra', '-Wshadow',
            '-static', '-static-libgcc', '-static-libstdc++',
            '-I', (Join-Path $pkg 'trimmed_core\include'), '-I', $pkg)

$results = @()

function Invoke-HostTest {
    param(
        [string]$Name,
        [string]$Source,
        [string[]]$Includes = @(),
        [string[]]$ExtraSources = @(),
        [string[]]$Defines = @()
    )
    $exe = Join-Path $work ($Name + '.exe')
    $log = Join-Path $OutDir ($Name + '.log')
    $arguments = @($common)
    $arguments += $Defines
    foreach ($inc in $Includes) { $arguments += @('-I', $inc) }
    $arguments += @($Source) + $ExtraSources + $replaySources + $coreSources
    $arguments += @('-o', $exe)

    $lines = @("# test: $Name", "# compiler: $Gxx", "# command: `"$Gxx`" " + ($arguments -join ' '))
    $build = & $Gxx @arguments 2>&1
    $lines += "# build exit: $LASTEXITCODE"
    if ($build) { $lines += ($build | ForEach-Object { "  $_" }) }
    $result = 'BUILD_FAILED'
    if ($LASTEXITCODE -eq 0) {
        $run = & $exe 2>&1
        $lines += "# run exit: $LASTEXITCODE"
        $lines += ($run | ForEach-Object { "  $_" })
        $result = if ($LASTEXITCODE -eq 0) { 'PASS' } else { 'FAIL' }
        Write-Host ($run | Out-String)
    }
    $lines += "# RESULT: $result"
    $lines | Set-Content -Encoding UTF8 $log
    $script:results += [pscustomobject]@{ Test = $Name; Result = $result; Log = $log }
}

function Invoke-ArmCompile {
    $sources = @(
        (Join-Path $pkg 'observation_replay/ins_replay.cpp'),
        (Join-Path $pkg 'trimmed_core\src\quad_core.cpp'),
        (Join-Path $pkg 'trimmed_core\src\quad_models.cpp'))
    $object = Join-Path $work 'ins_replay_arm.o'
    $log = Join-Path $OutDir 'arm_m3_replay.log'
    $lines = @('# Cortex-M7 compile check', "# compiler: $ArmGxx")
    $ok = $true
    foreach ($source in $sources) {
        $object = Join-Path $work ((Split-Path $source -Leaf) + '.o')
        $arguments = @('-std=c++14', '-fno-exceptions', '-fno-rtti', '-fno-threadsafe-statics',
                       '-mcpu=cortex-m7', '-mthumb', '-mfpu=fpv5-d16', '-mfloat-abi=hard',
                       '-O2', '-Wall', '-Wextra', '-Werror',
                       '-I', (Join-Path $pkg 'trimmed_core\include'), '-I', $pkg,
                       '-c', $source, '-o', $object)
        $lines += "# command: `"$ArmGxx`" " + ($arguments -join ' ')
        $output = & $ArmGxx @arguments 2>&1
        $lines += "# exit: $LASTEXITCODE"
        if ($output) { $lines += ($output | ForEach-Object { "  $_" }) }
        if ($LASTEXITCODE -ne 0) { $ok = $false; continue }
        $bin = Split-Path $ArmGxx -Parent
        $lines += (& (Join-Path $bin 'arm-none-eabi-size.exe') $object 2>&1 | ForEach-Object { "  $_" })
        $symbols = & (Join-Path $bin 'arm-none-eabi-nm.exe') -u $object 2>&1
        $lines += '# undefined symbols'
        $lines += ($symbols | ForEach-Object { "  $_" })
        $heap = $symbols | Select-String -Pattern 'malloc|free|operator new|__cxa_throw|_Unwind'
        $lines += '# heap/exception symbols: ' + $(if ($heap) { ($heap | ForEach-Object { $_.Line }) -join ', ' } else { 'none' })
    }
    $lines += '# RESULT: ' + $(if ($ok) { 'PASS' } else { 'FAIL' })
    $lines | Set-Content -Encoding UTF8 $log
    Write-Host "ARM compile (m3): $(if ($ok) { 'PASS' } else { 'FAIL' })"
    $script:results += [pscustomobject]@{ Test = 'arm_compile_m3'; Result = $(if ($ok) { 'PASS' } else { 'FAIL' }); Log = $log }
}

Invoke-HostTest -Name 'test_replay' -Source (Join-Path $PSScriptRoot 'test_replay.cpp')
Invoke-HostTest -Name 'test_m3_bridge' -Source (Join-Path $PSScriptRoot 'test_m3_bridge.cpp') `
    -Includes $contractIncludes `
    -ExtraSources @((Join-Path $pkg 'observation_replay/ins_observation.cpp'))
Invoke-HostTest -Name 'test_cov_decimation' -Source (Join-Path $PSScriptRoot 'test_cov_decimation.cpp')
Invoke-HostTest -Name 'test_replay_admission' -Source (Join-Path $PSScriptRoot 'test_replay_admission.cpp')
# Same admission test under the bench-only profile macro, so both branches of
# the compile-time replay span bound are compiled and exercised (CR
# M3-REPLAY-ADMIT-02).  The define is passed to every TU in the compile command
# so ins_replay.cpp and the test see the same kImuSlots/kMaxReplaySpanUs.
Invoke-HostTest -Name 'test_replay_admission_bench' `
    -Source (Join-Path $PSScriptRoot 'test_replay_admission.cpp') `
    -Defines @('-DFLIGHT_M3_BENCH_ALL_AIDING')
Invoke-ArmCompile

$results | Format-Table -AutoSize | Out-String | Write-Host
$results | ConvertTo-Json -Depth 4 | Set-Content -Encoding UTF8 (Join-Path $OutDir 'm3_tests_summary.json')
$failed = @($results | Where-Object { $_.Result -ne 'PASS' })
if ($failed.Count -gt 0) { exit 1 }
exit 0
