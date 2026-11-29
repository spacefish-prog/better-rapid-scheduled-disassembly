# missile_fx: puts a "Missile FX toggle" shortcut on the desktop (no console window).
$root = Split-Path -Parent $PSScriptRoot
$target = Join-Path $root "box\missile_fx_toggle.ps1"
$desk = [Environment]::GetFolderPath('Desktop')
$lnk = Join-Path $desk "Missile FX toggle.lnk"
$sh = New-Object -ComObject WScript.Shell
$s = $sh.CreateShortcut($lnk)
$s.TargetPath = "$env:SystemRoot\System32\WindowsPowerShell\v1.0\powershell.exe"
$s.Arguments = "-NoProfile -ExecutionPolicy Bypass -WindowStyle Hidden -File `"$target`""
$s.WorkingDirectory = $root
$s.IconLocation = "$env:SystemRoot\System32\imageres.dll,101"
$s.Description = "Turn the airborne explosion volumetric effects on or off"
$s.Save()
Write-Host "shortcut: $lnk"
