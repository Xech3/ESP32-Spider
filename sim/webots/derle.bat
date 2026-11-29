@echo off
rem Spideresp: src\main.cpp'yi Webots simulasyonu icin derler.
rem Kodunu VS Code'da degistirdikten sonra bunu calistir, sonra Webots'ta Reload World (Ctrl+Shift+R).
setlocal
set "WEBOTS_HOME=C:\Program Files\Webots"
rem mingw64\bin\cpp: derleyicinin ihtiyac duydugu DLL'ler (libwinpthread-1.dll vb.) burada
set "PATH=%WEBOTS_HOME%\msys64\mingw64\bin;%WEBOTS_HOME%\msys64\mingw64\bin\cpp;%WEBOTS_HOME%\msys64\usr\bin;%PATH%"

rem Webots'ta calisan eski kontrolcu exe dosyasini kilitler; once onu kapat
taskkill /IM spider_esp32.exe /F >nul 2>&1

rem gcc gecici dosyalari icin yazilabilir bir klasor
set "TMP=%LOCALAPPDATA%\Temp"
set "TEMP=%LOCALAPPDATA%\Temp"

cd /d "%~dp0controllers\spider_esp32"
rem cikti hem ekrana hem derle_log.txt dosyasina (hata olursa Claude bu dosyayi okuyabilir)
make -B "WEBOTS_HOME_PATH=C:/Program\ Files/Webots" > "%~dp0derle_log.txt" 2>&1
set HATA=%errorlevel%
type "%~dp0derle_log.txt"
if not "%HATA%"=="0" (
  echo.
  echo *** DERLEME HATASI - yukaridaki mesajlara bak ***
  echo.
  pause
  exit /b 1
)
echo.
echo ============================================================
echo  Derleme tamam.
echo  Simdi Webots'ta spider_esp32.wbt dunyasini ac
echo  ya da acik ise Reload World yap (Ctrl+Shift+R).
echo  "Spideresp Seri Monitor" penceresi o zaman acilir.
echo ============================================================
echo.
pause
