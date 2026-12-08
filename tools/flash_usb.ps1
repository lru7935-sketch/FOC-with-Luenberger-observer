<#
  USB DFU 烧录脚本（VS Code 任务用）

  用法：
    powershell -NoProfile -ExecutionPolicy Bypass -File tools\flash_usb.ps1
    powershell -NoProfile -ExecutionPolicy Bypass -File tools\flash_usb.ps1 -Erase     # 先全片擦除
    powershell -NoProfile -ExecutionPolicy Bypass -File tools\flash_usb.ps1 -NoDetach  # 烧完不 detach

  前提：先把 BOOT0 拉高 + 复位，设备以 "DFU in FS Mode" 出现在 USB1。
#>
param(
    [string]$Elf = (Join-Path $PSScriptRoot '..\build\Release\project.elf'),
    [switch]$Erase,
    [switch]$NoDetach
)

$ErrorActionPreference = 'Stop'

# 1) 找 STM32CubeProgrammer CLI：VS Code 扩展自带的 bundle，取版本最新的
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
    throw '找不到 STM32_Programmer_CLI.exe（装一下 STM32 VS Code 扩展，会带 programmer bundle）'
}

# 2) 固件必须在
$Elf = [System.IO.Path]::GetFullPath($Elf)
if (-not (Test-Path $Elf)) {
    throw "找不到固件：$Elf（先在 VS Code 里 Build 一遍）"
}

# 3) CLI 对中文路径不友好，先拷到临时目录再烧
$tmp = Join-Path $env:TEMP ('fw_' + [Guid]::NewGuid().ToString('N').Substring(0, 8) + '.elf')
Copy-Item $Elf $tmp -Force

Write-Host "CLI : $cli"
Write-Host "ELF : $Elf"

$connect = @('-c', 'port=USB1')
if ($Erase) { $connect += @('-e', 'all') }

& $cli @connect @('-w', $tmp, '-v')
$code = $LASTEXITCODE
Remove-Item $tmp -Force -ErrorAction SilentlyContinue

if ($code -ne 0) {
    throw "烧录失败（exit $code）。确认 BOOT0 拉高并复位后，设备以 'DFU in FS Mode' 出现在 USB1。"
}

if (-not $NoDetach) {
    Write-Host '发送 DFU detach，让芯片跳出 bootloader ...'
    & $cli -c port=USB1 -detach
    Write-Host '提示：BOOT0 仍为高时，复位后还会回到 bootloader；BOOT0 拉低再复位才会跑应用。'
}

Write-Host '完成。'
