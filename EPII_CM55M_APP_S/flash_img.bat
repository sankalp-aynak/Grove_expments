@echo off
setlocal

:: Prompt for COM port
set /p COMPORT=Enter COM port (e.g., COM3): 

:: Step 1: Change to image generation directory
cd /d "%~dp0..\we2_image_gen_local"

:: Step 2: Copy the ELF file
echo Copying ELF file...
copy /Y "..\EPII_CM55M_APP_S\obj_epii_evb_icv30_bdv10\gnu_epii_evb_WLCSP65\EPII_CM55M_gnu_epii_evb_WLCSP65_s.elf" "input_case1_secboot\"

:: Step 3: Run image generation
echo Generating image...
we2_local_image_gen project_case1_blp_wlcsp.json

:: Step 4: Send image via XMODEM
echo Sending image over %COMPORT%...
python ..\xmodem\xmodem_send.py --port=COM%COMPORT% --baudrate=921600 --protocol=xmodem ^
  --file=..\we2_image_gen_local\output_case1_sec_wlcsp\output.img ^
  --model="..\model_zoo/tflm_fd_fm/0_fd_0x200000.tflite 0x200000 0x00000" ^
  --model="..\model_zoo/tflm_fd_fm/1_fm_0x280000.tflite 0x280000 0x00000" ^
  --model="..\model_zoo/tflm_fd_fm/2_il_0x32A000.tflite 0x32A000 0x00000" ^ 
  --model="model_zoo/calibration.bin 0x3ED000 0x00000" ^
  --model="model_zoo/vd56g3_patch.bin 0x3EE000 0x00000" ^
  --model="model_zoo/vd56g3_vt_patch.bin 0x3FB000 0x00000"

echo Done.
pause