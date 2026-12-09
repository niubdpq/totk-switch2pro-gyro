# TOTK Switch 2 Pro Gyro Compatibility

**Wireless motion controls for Tears of the Kingdom Recomp on Windows, using ConnectYourPro2 and DSU.**

An unofficial compatibility patch and graphical motion calibrator for the Nintendo Switch 2 Pro Controller. The connector supplies buttons through its virtual controller and motion through the local DSU protocol; the patched Recomp runtime consumes DSU motion directly.

## Features

- Wireless gyro input over DSU (`127.0.0.1:26760`, slot 0).
- Guided six-rotation calibration, resting-bias measurement, axis mixing and scaling.
- Live pitch, yaw and roll tuning, three motion models and smoothed gravity reference.
- Persistent calibration profile and a dedicated game launcher.
- Zero ongoing gravity-fusion correction, to avoid the sudden pitch acceleration observed in the original test setup.
- Local compilation using the existing Recomp build kit; no game files, keys, executables or proprietary game assets distributed here.

## Compatibility

| Component | Supported / tested configuration |
| --- | --- |
| Operating system | Windows |
| Controller | Switch 2 Pro Controller via Bluetooth |
| Connector | [ConnectYourPro2 gyro-fix fork](https://github.com/niubdpq/connectyourpro-gyro-fix-and-enhanced) |
| Recomp | [0.5.2](https://github.com/valentderah/totk-pc-recomp/releases/tag/v0.5.2), commit `a08476d1d70f9b88148bf60b630d14201d849fcb`, x86-64-v3 runtime |
| Game | 1.4.3 in the original test setup |
| Python | 3.10+ with Tkinter (standard Windows Python installer) |

The final calibration runtime and tuning were tested by the project owner in gameplay. The new consolidated installation script has been reviewed but not executed in Windows; a fresh installation has not been independently tested. Other Recomp releases, CPU variants, and controllers are not confirmed. This is experimental software, not an official upstream feature.

## Installation

1. Install and run the [ConnectYourPro2 fork](https://github.com/niubdpq/connectyourpro-gyro-fix-and-enhanced). Connect your controller and enable DSU. Keep the connector sensitivity fixed throughout calibration and subsequent gameplay.
2. Install and run TOTK Recomp 0.5.2 normally first. Keep the build kit and build cache. Close the game, setup application and Cemu before patching.
3. Download this repository using **Code → Download ZIP** and extract it. Open PowerShell inside the extracted folder.
4. Run the installer (use your own game path if different):

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\Install.ps1 -Install "C:\TOTK PC RECOMP\build-cache"
```

The installer uses the existing patch scripts in order and retains a separate pre-install backup. It downloads only the pinned upstream runtime source files. It checks the executable and archive for DSU/calibration markers and stops on incompatible or partially patched builds. Do not run the installer while a game rebuild is in progress.

If you already have the V9 calibration runtime installed, skip installation and open the calibrator:

```powershell
py .\scripts\totk_gyro_calibrator.py --install "C:\TOTK PC RECOMP\build-cache"
```

5. Select **Measure controller** in the calibrator. Follow the six 90-degree rotation prompts precisely. Close other DSU clients during measurements. Save the measured calibration, then select **Launch TOTK**.
6. Test aim with pitch, yaw and circular movements. Use **Apply live / save** to save any tuning changes. The runtime reads the profile while motion input is active.

After calibration, use `Launch TOTK with DSU.cmd` inside the game folder, with ConnectYourPro2 running. The calibrator does not need to remain open.

## Default tuning

| Setting | Default |
| --- | ---: |
| Motion model | World-relative (V8-style) |
| Pitch gain | 0.500 |
| Yaw gain | 2.000 |
| Roll gain | 1.000 |
| Gravity reference smoothing | 0.250 seconds |
| Reverse yaw output | Off |
| Ongoing gravity correction | 0.000 |

These are the rounded settings chosen after successful in-game tuning on the original setup. The measured calibration matrix is controller-specific; these settings alone do not replace physical calibration. The zero fusion gain and smoothed gravity reference are separate mechanisms. Disabling fusion correction may permit long-term orientation drift.

To apply these defaults to an existing profile without overwriting its measured matrix or bias:

```powershell
py .\scripts\totk_gyro_calibrator.py --install "C:\TOTK PC RECOMP\build-cache" --apply-defaults
```

## Updates and recovery

Back up `dsu_calibration.cfg`, the launcher, `totk.exe` and `build-kit/runtime/libtotkrt.a` before updating Recomp or enabling code-modifying cheats. Recomp can rebuild its executable, which may remove custom motion support. Do not restore an old executable over a newer game or cheat build without understanding that it also rolls back compiled changes. Backups made by the installer are in a timestamped sibling directory of the selected game folder; see the printed path. Restore only against the same game/build state and with TOTK closed. The calibrator's own restore button rolls back V9 to V8, not to stock Recomp.

If the game stops receiving motion, close it, ensure DSU is enabled and run:

```powershell
py .\scripts\totk_dsu_diagnose.py
```

Check the script's help/options if using a non-default path. Report your game/Recomp version, controller connection type, installer output and whether the original DSU stream works. Do not upload game files, keys or personal save data.

## Credits and licensing

- [TotK Recomp](https://github.com/valentderah/totk-pc-recomp) by Valiantsin Dzerakh and contributors (MIT); runtime source is fetched at the pinned upstream commit and patched locally.
- [ConnectYourPro2 gyro-fix fork](https://github.com/niubdpq/connectyourpro-gyro-fix-and-enhanced), including its original upstream contributors.
- Calibration integration and in-game tuning: `niubdpq`, with AI-assisted development.

The included upstream MIT notice is preserved for Recomp-related code; upstream projects retain their own licenses. This project is not affiliated with Nintendo, the Recomp maintainers or the original connector developers. It contains no Nintendo game assets, firmware or decryption keys. Use your own legally obtained game files.
