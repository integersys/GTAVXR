param([switch]$Remove)
$ErrorActionPreference = 'Stop'
$manifest = Join-Path $PSScriptRoot 'gtavxr_hand_layer.json'
$key = 'HKCU:\Software\Khronos\OpenXR\1\ApiLayers\Implicit'
if ($Remove) {
    if (Test-Path $key) { Remove-ItemProperty -Path $key -Name $manifest -ErrorAction SilentlyContinue }
    Write-Host "Removed $manifest"
    exit 0
}
if (-not (Test-Path $manifest)) { throw "Missing $manifest" }
if (-not (Test-Path (Join-Path $PSScriptRoot 'gtavxr_hand_layer.dll'))) { throw 'Missing gtavxr_hand_layer.dll next to the manifest' }
New-Item -Path $key -Force | Out-Null
New-ItemProperty -Path $key -Name $manifest -PropertyType DWord -Value 0 -Force | Out-Null
Write-Host "Registered $manifest"
