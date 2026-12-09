# Ball capture variants for ball_hold.py, one Isaac Sim at a time. Logs: logs/cap_*.log
$ErrorActionPreference = 'Continue'
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location $here
$variants = @(
  @{ tag = 'default'; args = @() },
  @{ tag = 'f10'; args = @('--max-force', '10') },
  @{ tag = 'f10_p050'; args = @('--max-force', '10', '--pocket-front', '0.50') },
  @{ tag = 'f15_k300_c30_p050'; args = @('--max-force', '15', '--k', '300', '--c', '30', '--pocket-front', '0.50') }
)
foreach ($v in $variants) {
  Write-Host "=== capture variant $($v.tag)" -ForegroundColor Cyan
  & pwsh -File "$here\run_logged.ps1" "cap_$($v.tag)" 'C:\isaacsim\python.bat' test_ball_hold.py --only-capture @($v.args)
}
Write-Host 'CAPTURE_SUITE_DONE'
'done' | Out-File "$here\logs\capture_suite.done"
