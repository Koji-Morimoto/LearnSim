# myext.robot.geometric_newton_moreclean の pure テストと実機 Kit ヘッドレステストを実行する。
param([switch]$Pure, [switch]$Kit)
$ErrorActionPreference = 'Continue'
[Console]::OutputEncoding = [Text.Encoding]::UTF8
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location $here
$env:PYTHONPATH = ''
$env:PYTHONUTF8 = '1'
if (-not $Pure -and -not $Kit) { $Pure = $true; $Kit = $true }
$isaac = if ($env:ISAAC_SIM_DIR) { $env:ISAAC_SIM_DIR } else { 'C:\isaacsim-6.2.0' }
$failed = @()

if ($Pure) {
    $log = Join-Path $here 'tests_pure\last_run.log'
    cmd /c "`"$isaac\python.bat`" -m unittest discover -s tests_pure -v > `"$log`" 2>&1"
    $code = $LASTEXITCODE
    Get-Content -Encoding UTF8 $log
    if ($code -ne 0) { $failed += 'pure' }
    Write-Output "== tests_pure: exit=$code"
}

if ($Kit) {
    $log = Join-Path $here 'tests_kit\last_run.log'
    cmd /c "`"$isaac\tools\myext\run_sim.bat`" `"$here\tests_kit\run_kit_tests.py`" > `"$log`" 2>&1"
    $code = $LASTEXITCODE
    Select-String -Path $log -Encoding UTF8 -Pattern '^\[PASS\]|^\[FAIL\]|^\[SUMMARY\]' | ForEach-Object { $_.Line }
    $hasFail = Select-String -Path $log -Encoding UTF8 -Pattern '^\[FAIL\]'
    $hasPass = Select-String -Path $log -Encoding UTF8 -Pattern '^\[SUMMARY\] \d+ passed, 0 failed'
    if ($code -ne 0 -or $hasFail -or -not $hasPass) {
        Get-Content -Encoding UTF8 $log | Select-Object -Last 40
        $failed += 'kit'
    }
    Write-Output "== tests_kit: exit=$code"
}

if ($failed.Count) { Write-Output "FAILED: $($failed -join ', ')"; exit 1 }
Write-Output 'ALL PASSED'
exit 0
