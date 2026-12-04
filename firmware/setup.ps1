# setup.ps1 — baixa o pico-sdk 2.1.1 e o FreeRTOS-Kernel V11.1.0 em .\lib e compila o firmware (Windows).
# Uso (PowerShell):   powershell -ExecutionPolicy Bypass -File .\setup.ps1
# Mais simples no Windows: instale a extensão "Raspberry Pi Pico" do VS Code (ela instala SDK, compilador,
# CMake e Ninja) e abra esta pasta por ela — veja o README.
$ErrorActionPreference = "Stop"
Set-Location $PSScriptRoot

$falta = @()
foreach ($c in @("git", "cmake", "ninja", "arm-none-eabi-gcc")) {
    if (-not (Get-Command $c -ErrorAction SilentlyContinue)) { $falta += $c }
}
if ($falta.Count -gt 0) {
    Write-Host "Faltam: $($falta -join ', ')"
    Write-Host "  Instale: Git for Windows, CMake, Ninja e o Arm GNU Toolchain (arm-none-eabi),"
    Write-Host "  ou use a extensão 'Raspberry Pi Pico' do VS Code, que instala tudo."
    exit 1
}

New-Item -ItemType Directory -Force lib | Out-Null
if (-not (Test-Path lib\pico-sdk)) {
    Write-Host ">> baixando pico-sdk 2.1.1"
    git clone --depth 1 --branch 2.1.1 https://github.com/raspberrypi/pico-sdk.git lib/pico-sdk
    git -C lib/pico-sdk submodule update --init --depth 1 lib/tinyusb
}
if (-not (Test-Path lib\FreeRTOS-Kernel)) {
    Write-Host ">> baixando FreeRTOS-Kernel V11.1.0"
    git clone --depth 1 --branch V11.1.0 https://github.com/FreeRTOS/FreeRTOS-Kernel.git lib/FreeRTOS-Kernel
}

$sdk = (Resolve-Path lib\pico-sdk).Path -replace '\\', '/'
$rtos = (Resolve-Path lib\FreeRTOS-Kernel).Path -replace '\\', '/'
cmake -S . -B build -G Ninja "-DPICO_SDK_PATH=$sdk" "-DFREERTOS_KERNEL_PATH=$rtos"
cmake --build build

Write-Host ""
Write-Host "Pronto: build\colher_rtos.uf2"
Write-Host "Gravar: segure BOOTSEL, ligue o Pico no USB e arraste o .uf2 para o drive RPI-RP2."
