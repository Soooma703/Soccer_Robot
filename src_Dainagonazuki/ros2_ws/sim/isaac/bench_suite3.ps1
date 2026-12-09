# The three agreed speed-ups: primitive collisions, 120 Hz physics, GPU physics. Visible window.
$py = 'C:\isaacsim\python.bat'
$m = '--model musashi_player_cad_rollers_prim'
$runs = @(
  @('import_prim',          "import_robot.py $m"),
  @('b3_prim_r10_gpu_120',  "bench_10robots.py $m --robots 10 --seconds 60 --gpu --dt 0.008333 --tag _dt120"),
  @('b3_prim_r10_cpu_120',  "bench_10robots.py $m --robots 10 --seconds 40 --dt 0.008333 --tag _dt120"),
  @('b3_prim_r10_gpu_240',  "bench_10robots.py $m --robots 10 --seconds 40 --gpu --tag _dt240")
)
foreach ($r in $runs) { & "$PSScriptRoot\run_logged.ps1" $r[0] $py $r[1] }
'SUITE_DONE' | Out-File (Join-Path $PSScriptRoot 'logs\suite3.done')
