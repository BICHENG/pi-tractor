@echo off
setlocal
where py >nul 2>&1
if errorlevel 1 (
    python "%~dp0find_board.py" --web
) else (
    py -3 "%~dp0find_board.py" --web
)
if errorlevel 1 (
    echo Install Python 3 or check the error above, then start the finder again.
    pause
)
