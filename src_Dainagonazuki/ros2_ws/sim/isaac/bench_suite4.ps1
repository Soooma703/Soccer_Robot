# Solver iteration count sweep (primitive collisions, 120 Hz, GPU). Visible window.
$py = 'C:\isaacsim\python.bat'
$m = '--model musashi_player_cad_rollers_prim --robots 10 --seconds 30 --gpu --dt 0.008333'
$runs = @(
  @('b4_it4',  "bench_10robots.py $m --iters 4 --tag _it4"),
  @('b4_it8',  "bench_10robots.py $m --iters 8 --tag _it8"),
  @('b4_r1_it4', "bench_10robots.py --model musashi_player_cad_rollers_prim --robots 1 --seconds 20 --gpu --dt 0.008333 --iters 4 --tag _it4")
)
foreach ($r in $runs) { & "$PSScriptRoot\run_logged.ps1" $r[0] $py $r[1] }
'SUITE_DONE' | Out-File (Join-Path $PSScriptRoot 'logs\suite4.done')
