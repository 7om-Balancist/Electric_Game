@echo off
rem ===========================================================================
rem  Bootloader 构建脚本（不依赖 Keil 图形界面，命令行直接出 boot.bin）
rem
rem  用法：双击或在 cmd 里执行
rem  产物：MDK-ARM\boot.axf / boot.bin / boot.map
rem
rem  烧录：ST-Link + STM32CubeProgrammer，烧到 0x08000000
rem ===========================================================================
setlocal
set KC=D:\stm32\Keil MDK\ARM\ARMCLANG\bin
set HERE=%~dp0
set OUT=%HERE%MDK-ARM
set CMSIS=%HERE%..\Drivers\CMSIS

if not exist "%KC%\armclang.exe" (
  echo [ERR] armclang not found: %KC%
  exit /b 1
)

echo [1/4] compile main.c
"%KC%\armclang" --target=arm-arm-none-eabi -mcpu=cortex-m4 -xc -std=c99 -O2 ^
  -DSTM32F407xx ^
  -I"%HERE%Inc" ^
  -I"%CMSIS%\Device\ST\STM32F4xx\Include" ^
  -I"%CMSIS%\Include" ^
  -c "%HERE%Src\main.c" -o "%OUT%\main.o"
if errorlevel 1 goto :err

echo [2/4] assemble startup
"%KC%\armasm" --cpu=Cortex-M4 "%OUT%\startup_stm32f407xx.s" -o "%OUT%\startup.o"
if errorlevel 1 goto :err

echo [3/4] link
"%KC%\armlink" --scatter="%OUT%\boot.sct" --entry=Reset_Handler ^
  --info=sizes --map ^
  --output="%OUT%\boot.axf" "%OUT%\startup.o" "%OUT%\main.o"
if errorlevel 1 goto :err

echo [4/4] fromelf -> boot.bin
"%KC%\fromelf" --bin --output="%OUT%\boot.bin" "%OUT%\boot.axf"
if errorlevel 1 goto :err

echo.
echo BUILD OK
for %%F in ("%OUT%\boot.bin") do echo   boot.bin = %%~zF bytes
exit /b 0

:err
echo.
echo BUILD FAILED
exit /b 1
