param([string]$VivadoBin='C:/Xilinx/Vivado/2024.2/bin')
$ErrorActionPreference='Stop'
$taskProcess=[System.Diagnostics.Process]::GetCurrentProcess()
$taskProcess.ProcessorAffinity=[IntPtr]56
$taskProcess.PriorityClass='BelowNormal'
$repo=Split-Path -Parent $PSScriptRoot
$source=Join-Path $repo 'maintenance/jtag_flash_helper'
$build=Join-Path $PSScriptRoot 'jtag_helper_tests.sim'
New-Item -ItemType Directory -Force $build | Out-Null
Push-Location $build
try {
    & (Join-Path $VivadoBin 'xvlog.bat') --sv `
        (Join-Path $source 'upstream/spiOverJtag_core.v') `
        (Join-Path $source 'upstream/xilinx_spiOverJtag.v') `
        (Join-Path $source 'flexray_gateway_jtag_helper.v') `
        (Join-Path $PSScriptRoot 'jtag_flash_helper_tb.sv') `
        (Join-Path $VivadoBin '../data/verilog/src/glbl.v')
    if($LASTEXITCODE -ne 0){throw 'Helper compile failed'}
    & (Join-Path $VivadoBin 'xelab.bat') work.jtag_flash_helper_tb work.glbl -L unisims_ver -s jtag_flash_helper --debug typical --mt 3 --timescale 1ns/1ps
    if($LASTEXITCODE -ne 0){throw 'Helper elaboration failed'}
    & (Join-Path $VivadoBin 'xsim.bat') jtag_flash_helper -runall
    $result=Get-Content xsim.log -Raw
    if($LASTEXITCODE -ne 0 -or $result -notmatch 'TEST_SUMMARY jtag_flash_helper failures=0' -or $result -match '(?m)^(Error|Failure|Fatal):') {throw 'Helper simulation failed'}
} finally {Pop-Location}
