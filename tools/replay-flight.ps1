# Runs a recording from the phone again with the vision of this source code and opens a page about it.
#   .\tools\replay-flight.ps1                  fetches the newest recording from the phone (USB debugging)
#   .\tools\replay-flight.ps1 path\to\drive.flight
param([string]$File = "", [switch]$NoOpen)
$ErrorActionPreference = "Stop"
$root = Split-Path $PSScriptRoot -Parent
if (-not $File) {
    $adb = (Get-Command adb -ErrorAction SilentlyContinue).Source
    $line = Select-String -Path "$root\local.properties" -Pattern '^sdk\.dir=(.+)$' -ErrorAction SilentlyContinue
    if (-not $adb -and $line) { $adb = ($line.Matches[0].Groups[1].Value -replace '\\\\', '\' -replace '\\:', ':') + "\platform-tools\adb.exe" }
    if (-not $adb) { throw "adb not found. Give the recording's path instead." }
    $dir = "/sdcard/Android/data/io.github.invinciblexray.andropi.debug/files/flights"
    $name = (& $adb shell "ls -t $dir | head -1") | Select-Object -First 1
    if (-not $name) { throw "No recording found on the phone." }
    New-Item -ItemType Directory -Force "$root\flights" | Out-Null
    $File = "$root\flights\$($name.Trim())"
    & $adb pull "$dir/$($name.Trim())" $File
    if ($LASTEXITCODE -ne 0) { throw "Copying from the phone failed." }
}
$File = (Resolve-Path $File).Path
$env:ANDROPI_FLIGHT = $File
Remove-Item "$File.txt", "$File.html" -ErrorAction SilentlyContinue
Push-Location $root
try { & .\gradlew.bat testDebugUnitTest --tests "*FlightReplayTool*" --rerun --console=plain -q } finally { Pop-Location; Remove-Item Env:ANDROPI_FLIGHT }
if (-not (Test-Path "$File.txt")) { throw "The replay failed, see the messages above." }
Get-Content "$File.txt"
if (-not $NoOpen) { Start-Process "$File.html" }
