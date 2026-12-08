<#
  Release 构建脚本（VS Code 任务用）
  自动把 STM32 工具链加进 PATH，然后 configure + build。
#>
$ErrorActionPreference = 'Stop'

# 把 STM32 扩展自带的 arm-none-eabi-gcc 加到 PATH（取版本最新的）
$gccRoot = Join-Path $env:LOCALAPPDATA 'stm32cube\bundles\gnu-tools-for-stm32'
if (Test-Path $gccRoot) {
    $gcc = Get-ChildItem $gccRoot -Directory |
        Sort-Object Name -Descending |
        ForEach-Object { Join-Path $_.FullName 'bin' } |
        Where-Object { Test-Path (Join-Path $_ 'arm-none-eabi-gcc.exe') } |
        Select-Object -First 1
    if ($gcc) {
        $env:PATH = $gcc + ';' + $env:PATH
        Write-Host "工具链: $gcc"
    }
}

$proj = Resolve-Path (Join-Path $PSScriptRoot '..')
Push-Location $proj
try {
    if (-not (Test-Path 'build\Release\CMakeCache.txt')) {
        Write-Host '配置 CMake（Release）...'
        cmake --preset Release
    }

    cmake --build --preset Release
    if ($LASTEXITCODE -ne 0) { throw "构建失败（exit $LASTEXITCODE）" }
}
finally {
    Pop-Location
}
