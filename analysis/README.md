# Log analysis

Scripts behind the log-based failure analysis (Zenodo deposit). Python 3 only, **no ROS needed**.

```bash
pip install -r analysis/requirements.txt
bash analysis/reproduce.sh          # about 20 s; writes analysis/work/derived and analysis/work/figures
```

Compare `analysis/work/derived/` with `data/derived/`, and `analysis/work/figures/` with `figures/paper/` (Fig. 3–11).
What happened when this was run is described in `docs/KNOWN_ISSUES.md` (B1).

| Script | Purpose |
|--------|---------|
| `ulog_reader.py` | Minimal pure-Python PX4 ULog reader |
| `mcap_ros2_reader.py` | Minimal pure-Python MCAP / ROS 2 CDR reader |
| `stage_a_log_analysis.py` | Recomputes the report's real-flight (CSV) and simulation statistics |
| `stage_a_ulog_analysis.py` | Flight inventory, barometer and GNSS height behaviour across the ULogs |
| `gnss_health.py` | GNSS receiver health table |
| `bag_analysis.py` | Flight phases, attitude-corrected marker offset, camera-mount and time-offset self-calibration, ground-level drift |
| `sensitivity_analysis.py` | Sensitivity of the results to calibration choices, including a held-out check |
| `make_figures.py` | Builds Figures 3–11 |

The analysis scripts were written with help from a generative AI tool and checked by the authors
against the raw logs (as stated in the Zenodo README).
