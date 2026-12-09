# Split render and physics cost, all in this visible window.
$py = 'C:\isaacsim\python.bat'
$runs = @(
  @('b2_s10_render',   'bench_10robots.py --robots 10 --seconds 20 --simple --mode render'),
  @('b2_s10_physics',  'bench_10robots.py --robots 10 --seconds 20 --simple --mode physics'),
  @('b2_r10_render',   'bench_10robots.py --robots 10 --seconds 20 --mode render'),
  @('b2_r10_physics',  'bench_10robots.py --robots 10 --seconds 30 --mode physics'),
  @('b2_r10_physics_gpu', 'bench_10robots.py --robots 10 --seconds 30 --mode physics --gpu')
)
foreach ($r in $runs) { & "$PSScriptRoot\run_logged.ps1" $r[0] $py $r[1] }
'SUITE_DONE' | Out-File (Join-Path $PSScriptRoot 'logs\suite2.done')
