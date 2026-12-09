# Run a command in this (visible) window, tee its output to logs\<name>.log,
# and finish with "RUN_DONE exit=<code>".
# usage: powershell -NoExit -File run_logged.ps1 <name> <command line...>
param([Parameter(Mandatory)][string]$Name, [Parameter(ValueFromRemainingArguments)][string[]]$Cmd)
$logs = Join-Path $PSScriptRoot 'logs'
New-Item -ItemType Directory -Force $logs | Out-Null
$log = Join-Path $logs "$Name.log"
$line = $Cmd -join ' '
Write-Host "== $line" -ForegroundColor Cyan
"RUN_START $(Get-Date -Format HH:mm:ss)" | Out-File -FilePath (Join-Path $logs "$Name.times") -Encoding utf8
Push-Location $PSScriptRoot
cmd /c "$line 2>&1" | Tee-Object -FilePath $log
$code = $LASTEXITCODE
Pop-Location
"RUN_DONE exit=$code" | Tee-Object -FilePath $log -Append
"RUN_END $(Get-Date -Format HH:mm:ss)" | Out-File -FilePath (Join-Path $logs "$Name.times") -Append -Encoding utf8
