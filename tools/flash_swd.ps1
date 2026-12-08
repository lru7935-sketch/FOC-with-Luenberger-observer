<#
  ST-Link（SWD）烧录脚本（VS Code 任务用）

  用法：
    powershell -NoProfile -ExecutionPolicy Bypass -File tools\flash_swd.ps1
    powershell -NoProfile -ExecutionPolicy Bypass -File tools\flash_swd.ps1 -UnderReset   # connect under reset（NRST 必须接）

  接线：SWDIO→PA13、SWCLK→PA14、GND→GND、NRST→NRST（建议）
  BOOT0 高不影响 SWD；但 BOOT0 为高时复位后芯片仍会进 bootloader。
#>
param(
    [string]$Elf = (Join-Path $PSScriptRoot '..\build\Release\project.elf'),
    [switch]$UnderReset
)

$ErrorActionPreference = 'Stop'

$cli = $null
$bundleRoot = Join-Path $env:LOCALAPPDATA 'stm32cube\bundles\programmer'
if (Test-Path $bundleRoot) {
    $cli = Get-ChildItem $bundleRoot -Directory |
        Sort-Object Name -Descending |
        ForEach-Object { Join-Path $_.FullName 'bin\STM32_Programmer_CLI.exe' } |
        Where-Object { Test-Path $_ } |
        Select-Object -First 1
}
if (-not $cli) {
    throw '找不到 STM32_Programmer_CLI.exe'
}

$Elf = [System.IO.Path]::GetFullPath($Elf)
if (-not (Test-Path $Elf)) {
    throw "找不到固件：$Elf（先 Build 一遍）"
}

$tmp = Join-Path $env:TEMP ('fw_' + [Guid]::NewGuid().ToString('N').Substring(0, 8) + '.elf')
Copy-Item $Elf $tmp -Force

Write-Host "CLI : $cli"
Write-Host "ELF : $Elf"

$connect = @('-c', 'port=SWD')
if ($UnderReset) { $connect = @('-c', 'port=SWD', 'mode=UR') }

& $cli @connect @('-w', $tmp, '-v', '-rst')
$code = $LASTEXITCODE
Remove-Item $tmp -Force -ErrorAction SilentlyContinue

if ($code -ne 0) {
    throw "烧录失败（exit $code）。检查 ST-Link 接线（GND 必须共地、SWDIO/SWCLK 别接反）。"
}

Write-Host '完成（已硬件复位）。'
