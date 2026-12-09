$py = 'C:\isaacsim\python.bat'
& "$PSScriptRoot\run_logged.ps1" import_merged $py 'import_robot.py --model musashi_player_cad_rollers_merged --merge'
& "$PSScriptRoot\run_logged.ps1" b9_merged_final $py 'bench_fast.py --model musashi_player_cad_rollers_merged --robots 10 --seconds 60 --hz 120 --fabric --tag _merged'
'SUITE_DONE' | Out-File (Join-Path $PSScriptRoot 'logs\suite9.done')
