@echo off
REM ============================================================================
REM isaac-sim-tracy.bat
REM   Isaac Sim GUI を Tracy プロファイラ（CPU + RTX GPU ゾーン有効）で起動するラッパー。
REM   元の isaac-sim.bat は変更せず、Tracy 用の Kit 設定だけを付与して呼び出す。
REM
REM 使い方:
REM   1. 本バッチを実行して Isaac Sim GUI を起動する。
REM   2. 同梱の Tracy.exe を開き Connect する（または capture.exe -f -o out.tracy で自動保存する）。
REM   3. 追加の Kit 引数があれば後ろにそのまま渡せる（例: isaac-sim-tracy.bat --no-ros-env）。
REM
REM 注意:
REM   --num-cameras や --num-frames は benchmark_camera.py 専用の Python 引数であり、
REM   Isaac Sim GUI 本体のオプションではないため、このバッチには含めない。
REM ============================================================================
setlocal

call "%~dp0isaac-sim.bat" ^
  --/app/profilerBackend=tracy ^
  --/app/profileFromStart=true ^
  --/profiler/gpu/tracyInject/enabled=true ^
  --/profiler/gpu/tracyInject/msBetweenClockCalibration=0 ^
  --/rtx/addTileGpuAnnotations=true ^
  --/plugins/carb.profiler-tracy.plugin/fibersAsThreads=false ^
  --/plugins/carb.profiler-tracy.plugin/instantEventsAsMessages=true ^
  --/profiler/channels/carb.events/enabled=false ^
  --/profiler/channels/carb.tasking/enabled=false ^
  --/app/profilerMask=1 ^
  %*
