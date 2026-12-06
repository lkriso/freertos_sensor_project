$projectRoot = Split-Path -Parent $PSScriptRoot
$pidFile = Join-Path $projectRoot 'test_results\runtime\logger.pid'

if (-not (Test-Path -LiteralPath $pidFile)) {
    Write-Output 'No background runtime logger PID file found.'
    exit 0
}

$loggerPid = [int](Get-Content -LiteralPath $pidFile -Raw).Trim()
$loggerProcess = Get-Process -Id $loggerPid -ErrorAction SilentlyContinue
$expectedPython = Join-Path $env:USERPROFILE '.platformio\penv\Scripts\python.exe'
if (-not $loggerProcess -or $loggerProcess.ProcessName -ne 'python' -or
    $loggerProcess.Path -ne $expectedPython) {
    Remove-Item -LiteralPath $pidFile -Force
    Write-Output 'The recorded logger process is no longer running.'
    exit 0
}

Stop-Process -Id $loggerPid -Force
Remove-Item -LiteralPath $pidFile -Force
Write-Output 'Runtime logger stopped; COM3 is free.'
