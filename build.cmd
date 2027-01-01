@echo off
setlocal
set "CSC=%WINDIR%\Microsoft.NET\Framework64\v4.0.30319\csc.exe"
if not exist "%CSC%" set "CSC=%WINDIR%\Microsoft.NET\Framework\v4.0.30319\csc.exe"
pushd "%~dp0" || exit /b 1
set "SRC=."
if exist "src\Program.cs" set "SRC=src"
"%CSC%" /nologo /utf8output /codepage:65001 /langversion:5 /warnaserror+ /target:winexe /optimize+ /platform:anycpu /out:RobotTraceViewer.exe /reference:System.Windows.Forms.dll /reference:System.Drawing.dll /reference:System.Runtime.Serialization.dll "%SRC%\Program.cs" "%SRC%\MainForm.cs" "%SRC%\PlotControls.cs" "%SRC%\LogData.cs" "%SRC%\Course.cs" "%SRC%\WheelTrajectory.cs" "%SRC%\SensorTrajectory.cs" "%SRC%\SensorTiming.cs" "%SRC%\SensorFilter.cs" "%SRC%\SensorFit.cs" "%SRC%\Wave.cs" "%SRC%\ViewerSettings.cs" "%SRC%\FormulaSuggestions.cs" "%SRC%\WhiteLine.cs" "%SRC%\WhiteLineDrift.cs" "%SRC%\HeadingAdjustment.cs" "%SRC%\CrossingAdjustment.cs" "%SRC%\GoalAdjustment.cs"
set "RC=%ERRORLEVEL%"
popd
exit /b %RC%
