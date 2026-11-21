@echo off
chcp 936 >nul
title Keil 工程瘦身
rem ================================================================
rem  Keil 工程瘦身  --  只删编译中间产物，源码和工程配置一个都不动
rem
rem    双击本文件                = 清理本文件所在的文件夹
rem    把工程文件夹拖到本文件上  = 清理那个文件夹
rem
rem  删掉的东西 Keil 下次编译会自动重建，不影响工程
rem  想扩大/缩小清理范围，改下面的 call :Scan 列表即可
rem ================================================================

set "TARGET=%~1"
if "%TARGET%"=="" set "TARGET=%~dp0."
pushd "%TARGET%" 2>nul
if errorlevel 1 (
    echo.
    echo    目录不存在：%TARGET%
    echo.
    pause
    exit /b 1
)
set "TARGET=%CD%"
popd

echo.
echo ==================================================================
echo    Keil 工程瘦身
echo    目录：%TARGET%
echo ==================================================================
echo.
echo    将要清理的中间文件：

set /a T_N=0
set /a T_B=0

call :Scan "*.crf"              "浏览信息，最占地方"
call :Scan "*.o"                "目标文件"
call :Scan "*.d"                "依赖文件"
call :Scan "*.dep"              "依赖文件"
call :Scan "*.axf"              "可执行文件，调试用"
call :Scan "*.map"              "映射文件"
call :Scan "*.lst"              "列表文件"
call :Scan "*.lnp"              "链接器输入"
call :Scan "*.iex"              "下载文件"
call :Scan "*.__i"              "编译器中间文件"
call :Scan "*.bak"              "备份文件"
call :Scan "*.tmp"              "临时文件"
call :Scan "*.plg"              "编译日志"
call :Scan "*.tra"              "编译错误信息"
call :Scan "*.rpt"              "报告"
call :Scan "*.obj"              "老编译器产物"
call :Scan "*.omf"              "老编译器产物"
call :Scan "*.ddk"              "老编译器产物"
call :Scan "*.edk"              "老编译器产物"
call :Scan "*.build_log.htm"    "编译日志网页"
call :Scan "*JLinkLog.txt"      "JLink 日志"
call :Scan "*JLinkSettings.ini" "JLink 配置"

echo.
if "%T_N%"=="0" (
    echo    这个工程已经很干净了，没什么可清的。
    echo.
    pause
    exit /b 0
)

call :SizeText %T_B%
echo    ------------------------------------------------------------
echo    合计  %T_N% 个文件，可释放 %SZ%
echo.
echo    保留不动：源码 .c/.h、工程配置 .uvprojx/.ioc、固件 .hex/.bin、
echo              链接脚本 .sct、Keil 窗口布局 .uvguix
echo.
echo    按任意键开始清理（直接关掉这个窗口 = 取消）
pause >nul

call :Kill "*.crf"
call :Kill "*.o"
call :Kill "*.d"
call :Kill "*.dep"
call :Kill "*.axf"
call :Kill "*.map"
call :Kill "*.lst"
call :Kill "*.lnp"
call :Kill "*.iex"
call :Kill "*.__i"
call :Kill "*.bak"
call :Kill "*.tmp"
call :Kill "*.plg"
call :Kill "*.tra"
call :Kill "*.rpt"
call :Kill "*.obj"
call :Kill "*.omf"
call :Kill "*.ddk"
call :Kill "*.edk"
call :Kill "*.build_log.htm"
call :Kill "*JLinkLog.txt"
call :Kill "*JLinkSettings.ini"

echo.
echo ==================================================================
echo    清理完成：删除 %T_N% 个文件，释放 %SZ%
echo ==================================================================
echo.
echo    下次编译 Keil 会自动重建这些文件，工程不受影响。
echo.
pause
exit /b 0


rem ================= 下面是内部子程序，不用管 =================

:Scan
set /a SN=0
set /a SB=0
for /f "delims=" %%f in ('dir /s /b /a-d "%TARGET%\%~1" 2^>nul') do (
    set /a SN+=1
    set /a SB+=%%~zf
)
if "%SN%"=="0" goto :eof
call :SizeText %SB%
call :ShowOne "%~1" "%SN%" "%SB%" "%SZ%" "%~2"
goto :eof

:ShowOne
set /a T_N+=%~2
set /a T_B+=%~3
set "P=%~1                  "
echo      %P:~0,16%  %~2 个  %~4   %~5
goto :eof

:SizeText
set /a V=%~1
set "SZ=%V% B"
if %V% lss 1024 goto :eof
set /a K=%V%/1024
set "SZ=%K% KB"
if %V% lss 1048576 goto :eof
set /a M=%V%/1048576
set /a D=%V%/104857
set /a F=%D%-%M%*10
set "SZ=%M%.%F% MB"
goto :eof

:Kill
del /s /q "%TARGET%\%~1" >nul 2>nul
goto :eof