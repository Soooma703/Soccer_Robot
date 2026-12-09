# Download Isaac Sim 6.2.0 (Windows standalone) and extract it to C:\isaacsim.
# Run in a visible window: powershell -NoExit -File install_isaacsim.ps1
$ErrorActionPreference = 'Stop'
$url = 'https://downloads.isaacsim.nvidia.com/isaac-sim-standalone-6.2.0-windows-x86_64.zip'
$md5 = '86dabd127e9e8c225c239b41a8e3909b'
$zip = Join-Path $env:USERPROFILE 'Downloads\isaac-sim-standalone-6.2.0-windows-x86_64.zip'
$dest = 'C:\isaacsim'
$log = Join-Path $PSScriptRoot ('install_isaacsim_{0}.log' -f (Get-Date -Format 'HHmmss'))
Start-Transcript -Path $log -Force | Out-Null

Write-Host "== 1/4 download $url" -ForegroundColor Cyan
$full = 10528731217
if (-not (Test-Path $zip) -or (Get-Item $zip).Length -ne $full) {
  curl.exe -L -C - --fail -o $zip $url
  if ($LASTEXITCODE -ne 0) { throw "download failed ($LASTEXITCODE)" }
} else { Write-Host 'already downloaded' }
Write-Host ("size: {0:N2} GB" -f ((Get-Item $zip).Length / 1GB))

Write-Host "== 2/4 MD5 check" -ForegroundColor Cyan
$got = ((certutil.exe -hashfile $zip MD5)[1] -replace '\s','').ToLower()
Write-Host "expected $md5"; Write-Host "got      $got"
if ($got -ne $md5) { Write-Host 'MD5 mismatch (continuing, check the docs page)' -ForegroundColor Yellow }

Write-Host "== 3/4 extract to $dest" -ForegroundColor Cyan
New-Item -ItemType Directory -Force $dest | Out-Null
tar.exe -xf $zip -C $dest
if ($LASTEXITCODE -ne 0) { throw "extract failed ($LASTEXITCODE)" }

Write-Host "== 4/4 post_install.bat" -ForegroundColor Cyan
Push-Location $dest
if (Test-Path .\post_install.bat) { cmd /c post_install.bat }
Pop-Location
Get-ChildItem $dest -Filter *.bat | Select-Object Name
Write-Host 'ISAAC_INSTALL_DONE' -ForegroundColor Green
Stop-Transcript | Out-Null
