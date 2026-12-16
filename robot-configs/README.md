# Robot configs

Example hardware profiles. Copy one into the repo's gitignored `local/` folder and calibrate it for your robot.

| File | On the robot |
|---|---|
| `config_local.<example>.py` | Copy to `local/config_local.py`. `config.py` reads it last, so it overrides any constant for that robot. |
| `boot_config.<example>.txt` | A copy of `/boot/firmware/config.txt`. Not synced: edit the live file and this copy together. |
| `cmdline.<example>.txt` | A template for `/boot/firmware/cmdline.txt`. Not synced, and one line only. Keep your own `root=PARTUUID=` value and keep `isolcpus=3` (core 3 is the sensor core; see `Documentation/SETUP.md` step 10). |
| `config_local.py.example` | Template listing the common overrides. |

Examples: `pi5-example` (Pi 5) and `pi4-example` (Pi 4), both with the custom motor PCB. The daemon's
matching profiles are in `robosense/config/` (copied to `local/robosense.toml`).

`config.py`'s defaults must run on every robot; only what differs goes in `local/config_local.py`, and never
secrets (`OPENAI_API_KEY` goes in `local/robot.env`). `Documentation/SETUP.md` step 9 lists the `local/` files.

```bash
mkdir -p local
cp robot-configs/config_local.<example>.py local/config_local.py
```

Do not replace measured calibration with an example profile.
