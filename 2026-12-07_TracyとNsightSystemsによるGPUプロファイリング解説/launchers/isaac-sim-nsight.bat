@echo off
REM ============================================================================
REM isaac-sim-nsight.bat
REM   Isaac Sim GUI を NVTX マーカー出力有効で起動する Nsight Systems 向けラッパー。
REM   元の isaac-sim.bat は変更せず、NVTX バックエンド用の Kit 設定だけを付与して呼び出す。
REM
REM 使い方（重要: このバッチ単体を起動しただけでは .nsys-rep は保存されない）:
REM   方法 A（GUI から録る）:
REM     nsys-ui.exe を開き、Target application にこの isaac-sim-nsight.bat を指定して Start する。
REM   方法 B（CLI から録る）:
REM     nsys.exe profile --trace=cuda,nvtx,vulkan,wddm --delay=20 --duration=5 ^
REM       --output=isaac_gui_trace cmd /c isaac-sim-nsight.bat
REM     ※ SM Active などのハードウェア GPU 指標も録る場合は、管理者権限で
REM        --gpu-metrics-devices=all を追加する。
REM ============================================================================
setlocal

call "%~dp0isaac-sim.bat" ^
  --/app/profilerBackend=nvtx ^
  --/app/profileFromStart=true ^
  %*
