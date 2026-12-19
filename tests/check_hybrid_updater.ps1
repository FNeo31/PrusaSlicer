$ErrorActionPreference = 'Stop'
$installer = (Resolve-Path .\Output\PrusaSlicer_2.9.8_HybridScarf_Update_x64.exe).Path
$target = 'C:\b\upgrade-test'
New-Item -ItemType Directory -Path $target | Out-Null
Copy-Item .\portable\prusa-slicer.exe, .\portable\PrusaSlicer.dll -Destination $target

function Invoke-Updater($Folder) {
    $result = Start-Process $installer -ArgumentList @('/VERYSILENT', '/SUPPRESSMSGBOXES',
        '/NORESTART', '/LOG', "/DIR=$Folder") -Wait -PassThru
    return $result.ExitCode
}
function Add-TestMarker($File, $Marker) {
    $stream = [System.IO.File]::Open($File, [System.IO.FileMode]::Append)
    try { $stream.WriteByte($Marker) } finally { $stream.Dispose() }
}
function Assert-Hash($File, $Expected) {
    if ((Get-FileHash $File).Hash -ne $Expected) { throw "Unexpected contents: $File" }
}

$dll = Join-Path $target 'PrusaSlicer.dll'
$builtHash = (Get-FileHash $dll).Hash
Add-TestMarker $dll 17
$originalHash = (Get-FileHash $dll).Hash
if ((Invoke-Updater $target) -ne 0) { throw 'First update failed' }
Assert-Hash $dll $builtHash
Assert-Hash "$dll.before-hybrid" $originalHash
Add-TestMarker $dll 37
$priorHybridHash = (Get-FileHash $dll).Hash
if ((Invoke-Updater $target) -ne 0) { throw 'Repeat update failed' }
Assert-Hash $dll $builtHash
Assert-Hash "$dll.before-hybrid" $originalHash
Assert-Hash "$dll.before-hybrid-update-1" $priorHybridHash

$wrong = 'C:\b\wrong-version'
New-Item -ItemType Directory -Path $wrong | Out-Null
Copy-Item "$env:SystemRoot\System32\cmd.exe" (Join-Path $wrong 'prusa-slicer.exe')
Copy-Item $dll $wrong
$wrongDll = Join-Path $wrong 'PrusaSlicer.dll'
Add-TestMarker $wrongDll 67
$wrongHash = (Get-FileHash $wrongDll).Hash
if ((Invoke-Updater $wrong) -eq 0) { throw 'Updater accepted a wrong version' }
Assert-Hash $wrongDll $wrongHash
if (Test-Path "$wrongDll.before-hybrid") { throw 'Wrong version was unexpectedly backed up' }
Write-Host 'Updater tests passed: first update, repeat update, unchanged original backup, wrong version refused.'
