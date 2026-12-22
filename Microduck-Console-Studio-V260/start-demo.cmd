@echo off
rem Show page launcher: opens /showcase.html directly.
rem   start-demo.cmd                open the show page; connect later from the top-right "技术中控" link
rem   start-demo.cmd radxa@<duck-ip>  connect to that duck first, then open the show page
echo [Microduck showcase] https://github.com/kissqy/Microduck-kissqy
setlocal
set "MICRODUCK_CONSOLE_ROOT=%~dp0"
set "TARGET=%~1"
cd /d "%TEMP%"
set "PYTHONUTF8=1"
where py >nul 2>nul
if errorlevel 1 goto use_python
if "%TARGET%"=="" goto local_py
py -3 "%MICRODUCK_CONSOLE_ROOT%console.py" --ssh "%TARGET%" --feetech --demo --open --prompt-port
goto finish
:local_py
py -3 "%MICRODUCK_CONSOLE_ROOT%console.py" --dashboard --feetech --demo --open --prompt-port
goto finish
:use_python
if "%TARGET%"=="" goto local_python
python "%MICRODUCK_CONSOLE_ROOT%console.py" --ssh "%TARGET%" --feetech --demo --open --prompt-port
goto finish
:local_python
python "%MICRODUCK_CONSOLE_ROOT%console.py" --dashboard --feetech --demo --open --prompt-port
:finish
if errorlevel 1 pause
endlocal