<#
.SYNOPSIS
    Creates branded Windows Desktop shortcuts for every CYBR-Motion standalone C++20 example
    under Desktop\CYBR Examples\02 Cybr-Motion\.
#>
[CmdletBinding()]
param(
    [string]$BuildDir    = (Join-Path (Split-Path -Parent $PSScriptRoot) 'build-examples'),
    [string]$DesktopRoot = (Join-Path ([Environment]::GetFolderPath('Desktop')) 'CYBR Examples\02 Cybr-Motion')
)

$ErrorActionPreference = 'Stop'
$examplesDir = $PSScriptRoot
$repoRoot    = Split-Path -Parent $examplesDir

$iconCandidate = Join-Path (Split-Path -Parent $repoRoot) 'shortcut-icons\kinetendon-studio.ico'
$iconLoc = if (Test-Path $iconCandidate) { "$iconCandidate,0" } else { "$env:SystemRoot\System32\SHELL32.dll,21" }

New-Item -ItemType Directory -Force -Path $DesktopRoot | Out-Null
$wsh = New-Object -ComObject WScript.Shell

function Resolve-ExampleExe([string]$ExeName) {
    foreach ($cand in @(
        (Join-Path $BuildDir $ExeName),
        (Join-Path $BuildDir "Release\$ExeName"),
        (Join-Path $repoRoot "build\Release\$ExeName")
    )) {
        if (Test-Path $cand) { return (Resolve-Path $cand).Path }
    }
    throw "Example executable '$ExeName' not found under '$BuildDir'. Build with -DCYBR_MOTION_BUILD_EXAMPLES=ON first."
}

function New-Shortcut {
    param([string]$Name, [string]$Target, [string]$Arguments, [string]$WorkingDir, [string]$Description)
    $lnkPath = Join-Path $DesktopRoot "$Name.lnk"
    $sc = $wsh.CreateShortcut($lnkPath)
    $sc.TargetPath       = $Target
    $sc.Arguments        = $Arguments
    $sc.WorkingDirectory = $WorkingDir
    $sc.IconLocation     = $iconLoc
    $sc.Description      = $Description
    $sc.Save()
    Write-Host "  [OK] $lnkPath"
}

$items = @(
    @{ Name = '01 Humanoid Retargeter & 2-Bone IK';      Exe = 'cybr_motion_ex01_retargeter.exe';              Desc = 'Bind 22-joint skeleton, 2-bone Foot-Lock IK & 0.01-scale Armature check' }
    @{ Name = '02 Native C++20 Locomotion & KO';         Exe = 'cybr_motion_ex02_session_locomotion.exe';      Desc = 'Pure C++20 NativeCpp MuJoCo 3.3.7 walk + 19-body projectile KO' }
    @{ Name = '03 Ballistic Flip Arc & Staircase';       Exe = 'cybr_motion_ex03_traversal_and_flip_arc.exe';  Desc = 'Constant-gravity flip arc + multi-foot stair stance & Carbine ADS' }
    @{ Name = '04 Win32 Shared-Memory IPC Worker';       Exe = 'cybr_motion_ex04_ipc_client.exe';              Desc = '852-byte Shm ABI + live Win32 IPC Python worker step benchmark' }
)

Write-Host "Installing CYBR-Motion example shortcuts -> $DesktopRoot"
foreach ($item in $items) {
    $exePath = Resolve-ExampleExe $item.Exe
    New-Shortcut `
        -Name $item.Name `
        -Target $exePath `
        -Arguments '--pause' `
        -WorkingDir $repoRoot `
        -Description $item.Desc
}

$pwshExe = (Get-Command pwsh -ErrorAction SilentlyContinue)?.Source
if (-not $pwshExe) { $pwshExe = (Get-Command powershell -ErrorAction Stop).Source }
$ctestExe = (Get-Command ctest -ErrorAction Stop).Source
New-Shortcut `
    -Name 'Run All Cybr-Motion C++ Examples' `
    -Target $pwshExe `
    -Arguments "-NoProfile -Command `"& '$ctestExe' --test-dir '$BuildDir' --output-on-failure; Write-Host ''; Read-Host 'Press Enter to close'`"" `
    -WorkingDir $repoRoot `
    -Description 'Run all CYBR-Motion unit tests & standalone C++20 examples via CTest'

Write-Host "Installed 5 CYBR-Motion shortcuts successfully."
