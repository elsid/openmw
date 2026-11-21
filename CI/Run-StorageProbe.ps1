# Describes the storage a Windows CI job writes to and measures how long writing a save-sized file takes there, with
# Microsoft Defender as the image configures it and with its real-time protection off.

param(
    [string]$Workspace = (Get-Location).Path,
    [string]$Output = "storage_probe_output",
    [string[]]$ProbeArgs = @()
)

$ErrorActionPreference = "Continue"
$Output = [IO.Path]::GetFullPath((Join-Path (Get-Location).Path $Output))
New-Item -ItemType Directory -Force -Path $Output | Out-Null

function Show([string]$Title, [scriptblock]$Command) {
    "`n===== $Title"
    try {
        & $Command 2>&1 | Out-String -Width 4096
    } catch {
        "failed: $_"
    }
}

function Show-Defender {
    Show "Get-MpComputerStatus" {
        Get-MpComputerStatus | Format-List AMRunningMode, AMServiceEnabled, AntivirusEnabled, RealTimeProtectionEnabled,
            OnAccessProtectionEnabled, BehaviorMonitorEnabled, IoavProtectionEnabled, IsTamperProtected
    }
    Show "Get-MpPreference" {
        Get-MpPreference | Format-List DisableRealtimeMonitoring, DisableBehaviorMonitoring, DisableIOAVProtection,
            DisableScanningNetworkFiles, ExclusionPath, ExclusionProcess, ExclusionExtension
    }
}

function Show-Inventory {
    Show "OS" { Get-CimInstance Win32_OperatingSystem | Format-List Caption, Version, BuildNumber, TotalVisibleMemorySize }
    Show "Computer" { Get-CimInstance Win32_ComputerSystem | Format-List Manufacturer, Model, NumberOfLogicalProcessors }
    Show "Processor" { Get-CimInstance Win32_Processor | Format-List Name, NumberOfCores, NumberOfLogicalProcessors }
    Show "Get-Disk" { Get-Disk | Format-Table Number, FriendlyName, Model, BusType, PartitionStyle, Size -AutoSize }
    Show "Get-PhysicalDisk" {
        Get-PhysicalDisk | Format-Table DeviceId, FriendlyName, MediaType, BusType, Size -AutoSize
    }
    Show "Win32_DiskDrive" {
        Get-CimInstance Win32_DiskDrive | Format-Table Index, Model, InterfaceType, MediaType, Size -AutoSize
    }
    Show "Get-Partition" { Get-Partition | Format-Table DiskNumber, PartitionNumber, DriveLetter, Type, Size -AutoSize }
    Show "Get-Volume" {
        Get-Volume | Format-Table DriveLetter, FileSystemLabel, FileSystem, DriveType, Size, SizeRemaining -AutoSize
    }
    Show "Write cache" {
        Get-PhysicalDisk | ForEach-Object { $_ | Get-StorageAdvancedProperty } | Format-List
    }
    Show "fsutil behavior" { fsutil behavior query disablelastaccess; fsutil behavior query disable8dot3 }
    Show-Defender
    # Either is unreachable on the other provider or when the runner blocks the metadata server.
    Show "GCE metadata" {
        Invoke-RestMethod -TimeoutSec 3 -Headers @{ "Metadata-Flavor" = "Google" } `
            -Uri "http://169.254.169.254/computeMetadata/v1/instance/?recursive=true&alt=json" | ConvertTo-Json -Depth 8
    }
    Show "Azure metadata" {
        Invoke-RestMethod -TimeoutSec 3 -Headers @{ "Metadata" = "true" } `
            -Uri "http://169.254.169.254/metadata/instance?api-version=2021-02-01" | ConvertTo-Json -Depth 8
    }
    Show "Environment" { Get-ChildItem Env: | Sort-Object Name | Format-Table Name, Value -AutoSize -Wrap }
}

Show-Inventory | Tee-Object -FilePath (Join-Path $Output "inventory.log")

$Roots = [ordered]@{}
function Add-Root([string]$Label, [string]$Path) {
    if (-not $Path -or -not (Test-Path -LiteralPath $Path -PathType Container)) {
        return
    }
    $Full = [IO.Path]::GetFullPath($Path)
    if ($Roots.Values -contains $Full) {
        return
    }
    $Roots[$Label] = $Full
}

Add-Root "workspace" $Workspace
Add-Root "runner_temp" $env:RUNNER_TEMP
Add-Root "temp" $env:TEMP
foreach ($Drive in Get-Volume | Where-Object { $_.DriveType -eq "Fixed" -and $_.DriveLetter } | Sort-Object DriveLetter) {
    Add-Root "drive_$($Drive.DriveLetter)" "$($Drive.DriveLetter):\"
}

$Targets = @()
$Dirs = @()
foreach ($Label in $Roots.Keys) {
    $Dir = Join-Path $Roots[$Label] "storage_probe"
    try {
        New-Item -ItemType Directory -Force -Path $Dir -ErrorAction Stop | Out-Null
    } catch {
        "Skip ${Label}: $_"
        continue
    }
    "`n===== target ${Label}: $Dir"
    Get-Volume -FilePath $Dir | Format-Table DriveLetter, FileSystem, Size, SizeRemaining -AutoSize | Out-String
    $Targets += @("--target", "$Label=$Dir")
    $Dirs += $Dir
}

$Status = 0
function Invoke-Probe([string]$Label) {
    "`n===== storage probe: $Label"
    python scripts/storage_probe.py @Targets --label $Label --json (Join-Path $Output "storage_probe_$Label.json") @ProbeArgs
    if ($LASTEXITCODE -ne 0) {
        $script:Status = $LASTEXITCODE
    }
}

Invoke-Probe "defender_as_configured"

try {
    Set-MpPreference -DisableRealtimeMonitoring $true -ErrorAction Stop
    Show-Defender | Tee-Object -FilePath (Join-Path $Output "defender_off.log")
    Invoke-Probe "realtime_monitoring_off"
} catch {
    "Cannot turn off real-time monitoring: $_"
}

foreach ($Dir in $Dirs) {
    Remove-Item -Recurse -Force -LiteralPath $Dir -ErrorAction SilentlyContinue
}

exit $Status
