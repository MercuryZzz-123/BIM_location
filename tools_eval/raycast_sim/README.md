# raycast_sim

Mid-360 style raycast simulator for M2 tests.

Run tests:

```bash
PYTHONPATH=tools_eval/raycast_sim python3 -m pytest tools_eval/raycast_sim/tests -q
```

Create the default static 5s bag:

```bash
PYTHONPATH=tools_eval/raycast_sim python3 tools_eval/raycast_sim/scripts/simulate_209_door.py
```

Render one scan overlay:

```bash
PYTHONPATH=tools_eval/raycast_sim python3 tools_eval/raycast_sim/scripts/viz_scan.py \
  --pose 12.3 8.4 1.57 \
  --m-sem bim_offline/output/M_sem.npz \
  --output /tmp/scan_check.png
```
