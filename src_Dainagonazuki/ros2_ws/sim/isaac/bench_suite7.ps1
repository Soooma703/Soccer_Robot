# Final config: one rigid body per robot, full CAD visuals, textured turf, 120 Hz physics, Fabric.
$py = 'C:\isaacsim\python.bat'
& "$PSScriptRoot\run_logged.ps1" b8_uncapped $py 'bench_fast.py --robots 10 --seconds 40 --hz 120 --fabric --uncapped --tag _uncapped'
& "$PSScriptRoot\run_logged.ps1" b8_final $py 'bench_fast.py --robots 10 --seconds 60 --hz 120 --fabric --tag _final'
'SUITE_DONE' | Out-File (Join-Path $PSScriptRoot 'logs\suite8.done')
