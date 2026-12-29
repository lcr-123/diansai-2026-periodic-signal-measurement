[CmdletBinding()]
param(
    [switch]$SkipCompile
)

$ErrorActionPreference = 'Stop'
Set-StrictMode -Version Latest

$quartusBin = 'D:\intelFPGA\18.1\quartus\bin64'
$projectName = 'ZUOLAN_FPGA_OBJECT'
$projectDir = [System.IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\prj'))
$workspaceRoot = [System.IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..\..\..'))
$deployDir = Join-Path $workspaceRoot 'deploy\sdcard\IAP_FPGA'
$sofPath = Join-Path $projectDir "$projectName.sof"
$rbfPath = Join-Path $projectDir "$projectName.rbf"
$deployPath = Join-Path $deployDir 'FPGA.RBF'
$quartusSh = Join-Path $quartusBin 'quartus_sh.exe'
$quartusCpf = Join-Path $quartusBin 'quartus_cpf.exe'

foreach ($tool in @($quartusSh, $quartusCpf)) {
    if (-not (Test-Path -LiteralPath $tool -PathType Leaf)) {
        throw "Quartus tool not found: $tool"
    }
}

Push-Location $projectDir
try {
    if (-not $SkipCompile) {
        & $quartusSh --flow compile $projectName
        if ($LASTEXITCODE -ne 0) {
            throw "Quartus compile failed with exit code $LASTEXITCODE."
        }
    }

    if (-not (Test-Path -LiteralPath $sofPath -PathType Leaf)) {
        throw "SOF not found: $sofPath"
    }

    & $quartusCpf -c $sofPath $rbfPath
    if ($LASTEXITCODE -ne 0) {
        throw "RBF conversion failed with exit code $LASTEXITCODE."
    }

    New-Item -ItemType Directory -Force $deployDir | Out-Null
    Copy-Item -LiteralPath $rbfPath -Destination $deployPath -Force
    Get-Item -LiteralPath $deployPath | Select-Object FullName, Length, LastWriteTime
    Get-FileHash -Algorithm SHA256 -LiteralPath $deployPath
}
finally {
    Pop-Location
}
