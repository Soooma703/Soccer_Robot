$py = 'C:\isaacsim\python.bat'
& "$PSScriptRoot\run_logged.ps1" b10_f40 $py 'bench_fast.py --model musashi_player_cad_rollers_merged --robots 10 --seconds 60 --hz 120 --fabric --frame-rate 40 --tag _f40'
'SUITE_DONE' | Out-File (Join-Path $PSScriptRoot 'logs\suite10.done')
