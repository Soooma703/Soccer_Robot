# One rigid body per robot, full CAD visuals. Visible window.
$py = 'C:\isaacsim\python.bat'
$runs = @(
  @('b6_fast_120_f30',    'bench_fast.py --robots 10 --seconds 40 --hz 120 --tag _f30'),
  @('b6_fast_120_f30_fabric', 'bench_fast.py --robots 10 --seconds 40 --hz 120 --fabric --tag _f30')
)
foreach ($r in $runs) { & "$PSScriptRoot\run_logged.ps1" $r[0] $py $r[1] }
'SUITE_DONE' | Out-File (Join-Path $PSScriptRoot 'logs\suite6.done')
