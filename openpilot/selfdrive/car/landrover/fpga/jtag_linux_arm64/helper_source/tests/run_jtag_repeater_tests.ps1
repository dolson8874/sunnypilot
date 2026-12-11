param([string]$VivadoBin='C:/Xilinx/Vivado/2024.2/bin')
$ErrorActionPreference='Stop'
$taskProcess=[System.Diagnostics.Process]::GetCurrentProcess()
$taskProcess.ProcessorAffinity=[IntPtr]56
$taskProcess.PriorityClass='BelowNormal'
$repo=Split-Path -Parent $PSScriptRoot
$bridge=Join-Path $repo 'maintenance/jtag_flash_helper/upstream'
$source=Join-Path $repo 'maintenance/jtag_flash_repeater'
$build=Join-Path $PSScriptRoot 'jtag_repeater_tests.sim'
New-Item -ItemType Directory -Force $build | Out-Null
& 'C:/Program Files/Python39/python.exe' (Join-Path $PSScriptRoot 'prepare_jtag_repeater_tests.py') (Join-Path $build 'jtag_flash_repeater_tb.sv')
if($LASTEXITCODE -ne 0){throw 'SPI test adaptation failed'}
Push-Location $build
try {
    & (Join-Path $VivadoBin 'xvhdl.bat') --2008 (Join-Path $source 'flexray_repeater.vhd')
    if($LASTEXITCODE -ne 0){throw 'Repeater VHDL compile failed'}
    & (Join-Path $VivadoBin 'xvlog.bat') --sv `
        (Join-Path $bridge 'spiOverJtag_core.v') (Join-Path $bridge 'xilinx_spiOverJtag.v') `
        (Join-Path $source 'flexray_gateway_jtag_repeater.v') `
        (Join-Path $build 'jtag_flash_repeater_tb.sv') `
        (Join-Path $VivadoBin '../data/verilog/src/glbl.v')
    if($LASTEXITCODE -ne 0){throw 'Repeater compile failed'}
    & (Join-Path $VivadoBin 'xelab.bat') work.jtag_flash_repeater_tb work.glbl -L unisims_ver -s jtag_flash_repeater --debug typical --mt 3 --timescale 1ns/1ps
    if($LASTEXITCODE -ne 0){throw 'Repeater elaboration failed'}
    & (Join-Path $VivadoBin 'xsim.bat') jtag_flash_repeater -runall
    $result=Get-Content xsim.log -Raw
    if($LASTEXITCODE -ne 0 -or $result -notmatch 'TEST_SUMMARY jtag_flash_repeater failures=0' -or $result -notmatch 'REPEATER_TRAFFIC_PASS' -or $result -match '(?m)^(Error|Failure|Fatal):') {throw 'Repeater simulation failed'}
} finally {Pop-Location}
