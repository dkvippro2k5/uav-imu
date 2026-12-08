# Artifacts

| Item | Content | Created by |
|---|---|---|
| `results/` | B0/B1 scores (`scores_<method>.csv`), results table `summary.md`, figures `fig_time`, `fig_psd`, `fig_cases` | `python -m src.run_all` |
| `raw_check/` | spectrogram, PSD, time series and aliasing figures of the team data; `raw_summary.csv` | `make_data`, `plot_check` |
| `data_viewer/` | NeuroBEM data viewer: Clean and Raw, FFT | `export_viewer` |
| `insane_viewer/` | viewer of real vibration measurements from the INSANE dataset | `insane_viewer/export_insane.py` |
| `compare_viewer/` | comparison of simulated and real vibration | `export_compare` |
| `common_review/` | review of the common generator UAV-IMU-COMMON; stress-test trajectory | `common_review/analyze_common.py` |
| `*.html` (top level) | standalone versions of the pages, open by double-click | `build_standalone.py` |

Exported page data and the standalone `*.html` files are not committed (they contain NeuroBEM and INSANE data). This folder does not replace source code or work logs.
