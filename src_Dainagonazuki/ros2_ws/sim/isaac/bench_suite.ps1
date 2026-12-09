# Several benchmark runs, one after another, all in this visible window.
$py = 'C:\isaacsim\python.bat'
$runs = @(
  @('import_simple', 'import_robot.py --simple'),
  @('bench_r10_gpu',  'bench_10robots.py --robots 10 --seconds 40 --gpu'),
  @('bench_r1',       'bench_10robots.py --robots 1 --seconds 30'),
  @('bench_r10_dt120_gpu','bench_10robots.py --robots 10 --seconds 40 --gpu --dt 0.008333 --tag _dt120'),
  @('bench_s10',      'bench_10robots.py --robots 10 --seconds 40 --simple'),
  @('bench_s10_gpu',  'bench_10robots.py --robots 10 --seconds 40 --simple --gpu')
)
foreach ($r in $runs) { & "$PSScriptRoot\run_logged.ps1" $r[0] $py $r[1] }
'SUITE_DONE' | Out-File (Join-Path $PSScriptRoot 'logs\suite.done')
