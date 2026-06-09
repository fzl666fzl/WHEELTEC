# WHEELTEC L150Pro CCD Line Patrol

STM32/Keil project for a WHEELTEC L150Pro smart car. This version keeps the factory CCD line patrol structure and adapts it for dashed-line tracking plus zebra-crossing auto stop.

## Current Stable Behavior

- CCD line patrol speed: `RC_Velocity_CCD=350.0f/3.0f`
- Dashed-line support: holds the last valid CCD median for short gaps.
- Turn response:
  - `CCD_MAX_MEDIAN_STEP 64`
  - `CCD_KP=60,CCD_KI=180`
  - `Tank_Car_CCD_KP=45,Tank_Car_CCD_KI=180`
  - `Omni_Car_CCD_KP=12,Omni_Car_CCD_KI=140`
- Zebra stop logic:
  - Finds the center-near main white run.
  - Requires stable main-run width.
  - Requires enough white points on both left and right sides.
  - Sets `CCD_Zebra_Stop_Flag=1` after 2 confirmed frames.

## Important Paths

- Keil project: `USER/WHEELTEC.uvprojx`
- CCD detection: `HARDWARE/adc.c`
- CCD motion control: `BALANCE/balance.c`
- CCD parameters: `BALANCE/system.c`
- Behavioral tests: `tests/test_ccd_dashed_line.py`
- Prebuilt stable firmware: `firmware/WHEELTEC.hex`

## Verification

Run behavioral/source tests from this repository root:

```powershell
python -m unittest tests.test_ccd_dashed_line -v
```

Build with Keil from `USER`:

```powershell
D:\Keil_v5\UV4\UV4.exe -j0 -r WHEELTEC.uvprojx -t FreeRTOS -o build_current.log
```

Known stable verification result:

- Python tests: `Ran 16 tests ... OK`
- Keil rebuild: `0 Error(s), 0 Warning(s)`

## Notes

- Source C files are GBK encoded because of original Chinese comments. Use GBK-aware tools when editing them.
- Most build outputs are ignored by Git. The stable `firmware/WHEELTEC.hex` is kept separately for direct flashing.
