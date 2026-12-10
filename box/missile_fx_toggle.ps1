# missile_fx: desktop switch for the airborne explosion volumetric effects (missile / air-burst clouds, puff, fragments).
# Writes Saved Games\DCS\Scripts\MissileFX\mfx_airburst.txt (or DCS.openbeta) ("on" / "off"); the hook reads it at every
# airborne burst, so it applies to the next one - no DCS restart. Ground explosions are never affected.
Add-Type -AssemblyName System.Windows.Forms
Add-Type -AssemblyName System.Drawing
# Windows' Saved Games folder - a player may have moved it to another drive (Properties > Location), so ask Windows
# rather than assume %USERPROFILE%\Saved Games - then DCS's own sub-folder: "DCS" (current releases) or "DCS.openbeta"
# (older installs), whichever has missile_fx
$roots = @()
try {
    $v = (Get-ItemProperty "HKCU:\Software\Microsoft\Windows\CurrentVersion\Explorer\User Shell Folders" -ErrorAction Stop).'{4C5C32FF-BB9D-43b0-B5B4-2D72E54EAAA4}'
    if ($v) { $roots += [Environment]::ExpandEnvironmentVariables($v) }
} catch {}
$roots += Join-Path $env:USERPROFILE "Saved Games"
$sg = foreach ($r in $roots) { foreach ($n in @("DCS", "DCS.openbeta")) { Join-Path $r $n } }
$sg = $sg | Where-Object { Test-Path (Join-Path $_ "Scripts\MissileFX") } | Select-Object -First 1
if (-not $sg) { $sg = Join-Path $roots[0] "DCS" }
$flag = Join-Path $sg "Scripts\MissileFX\mfx_airburst.txt"

function Get-IsOn {
    if (-not (Test-Path $flag)) { return $true }
    return -not ((Get-Content $flag -Raw) -match 'off')
}

$form = New-Object System.Windows.Forms.Form
$form.Text = "Missile FX"
$form.ClientSize = New-Object System.Drawing.Size(300, 150)
$form.FormBorderStyle = 'FixedDialog'
$form.MaximizeBox = $false
$form.StartPosition = 'CenterScreen'
$form.TopMost = $true

$title = New-Object System.Windows.Forms.Label
$title.Text = "Airborne explosion volumetrics"
$title.Font = New-Object System.Drawing.Font("Segoe UI", 10, [System.Drawing.FontStyle]::Bold)
$title.AutoSize = $true
$title.Location = New-Object System.Drawing.Point(20, 12)
$form.Controls.Add($title)

$btn = New-Object System.Windows.Forms.Button
$btn.Size = New-Object System.Drawing.Size(260, 60)
$btn.Location = New-Object System.Drawing.Point(20, 40)
$btn.Font = New-Object System.Drawing.Font("Segoe UI", 14, [System.Drawing.FontStyle]::Bold)
$btn.FlatStyle = 'Flat'
$form.Controls.Add($btn)

$note = New-Object System.Windows.Forms.Label
$note.Text = "Applies to the next burst. No DCS restart needed."
$note.AutoSize = $true
$note.Location = New-Object System.Drawing.Point(20, 112)
$form.Controls.Add($note)

function Update-Button {
    if (Get-IsOn) { $btn.Text = "ON"; $btn.BackColor = [System.Drawing.Color]::FromArgb(120, 200, 120) }
    else          { $btn.Text = "OFF"; $btn.BackColor = [System.Drawing.Color]::FromArgb(220, 110, 110) }
}
$btn.Add_Click({
    $dir = Split-Path -Parent $flag
    if (-not (Test-Path $dir)) { New-Item -ItemType Directory -Force $dir | Out-Null }
    if (Get-IsOn) { Set-Content -Path $flag -Value "off" -Encoding Ascii }
    else          { Set-Content -Path $flag -Value "on" -Encoding Ascii }
    Update-Button
})
Update-Button
[void]$form.ShowDialog()
