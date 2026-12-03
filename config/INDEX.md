# Config / Bitfile Index

| Config file | Bitfile | Status | Used in example |
|---|---|---|---|
| `iir2nd_coupled.json` | `iir2nd_coupled_1ch.bit` | active | — |
| `iir2nd_coupled_2ch.json` | `iir2nd_coupled_2ch.bit` | active | — |
| `iir2nd_coupled_2ch_stream.json` | `iir2nd_coupled_2ch_stream.bit` | active | `iir2nd_coupled_example.py`, `stream4channel_overlaid.py` |
| `iir2nd_direct.json` | `iir2nd_direct_1ch.bit` | active | — |
| `iir2nd_direct_2ch.json` | `iir2nd_direct_2ch.bit` | active | — |
| `iir2nd_direct_gpio.json` | *(no matching bitfile)* | **check** | — |
| `mca_simple_1ch.json` | `mca_simple_1ch.bit` | active | `mca_example.py` |
| `mca_timestamp_1ch.json` | `mca_timestamp_1ch.bit` | active | `mca_timestamp_example.ipynb` |
| `pid_simple_1ch.json` | `pid_simple_1ch.bit` | active | — |
| `pid_simple_2ch.json` | `pid_simple_2ch.bit` | active | — |
| `stream_bram_4ch.json` | *(no matching bitfile)* | **check** | `stream4channel_bram_example.py` |
| `stream_cdma_4ch.json` | `stream_cdma_4ch.bit` | active | `stream4channel_cdma_example.py`, `stream_2devices_overlaid.py` |
| `stream_cdma_8ch.json` | *(no matching bitfile)* | **check** | — |
| `trig_logger.json` | `trig_logger.bit` | active | `trig_logger_example.py` |
| `trig_logger_clock_count.json` | `trig_logger_clock_count.bit` | active | `trig_logger_clock_count_example.py` |
| `z_control.json` | `z_control.bit` | active | — |
| `z_control_stream.json` | `z_control_stream.bit` | active | *(commented ref in `stream4channel_overlaid.py`)* |
| `z_control_v2_stream.json` | `z_control_v2_stream.bit` | active | `stream4channel_psd.py` |
| `z_control_v3_stream.json` | *(references `z_control_v2_stream.bit` — no v3 bitfile)* | **check** | — |
| `z_control_v4_stream.json` | `z_control_v4_stream.bit` | active | `stream5channel_overlaid.py`, `stream6channel_psd.py` |

## Notes

- **check**: config exists but no dedicated bitfile was found in `bitfiles/` — verify the correct bitfile path or whether this design has been built.
- `mca_example.py` references `config/mca_simple.json` (without `_1ch` suffix) — this may be a typo; the actual file is `mca_simple_1ch.json`.
- `trig_logger_clock_count.json` is the clock-counting variant of the same logger: it adds direction-change markers (`mark_en`, direction code 2, flip index in the energy field) that time a reference square wave on IN2, so the event timestamps can be put on a rubidium/GPS timebase in analysis. Separate bitfile and separate driver (`redpitaya_control/trig_logger_clock_count.py`) -- `trig_logger` deliberately has none of this, because a marker decoded as an event silently pollutes the energy spectrum. Call `split_markers()` before `unpack()`. A run can also write
`clock_cal.json` beside the records (`run(clock_cal=...)`) with the measured
ppm, its error and the span it covers; that is the reference calibration,
whereas `tiepoints.csv` is only the millisecond-level tie to the host clock. Same unconfirmed hardware items as `trig_logger.json` below, plus: set `dir_thr=0` while marking, or each reference edge gives two markers. See `redpitaya_fpga/docs/trig_logger_clock_count.md`.
- `trig_logger.json` is the digitally triggered 3-input logger (IN1 boxcar energy, IN2 direction, DIO trigger). Built and simulated, but not yet run on real hardware — the DIO pin numbering behind `trig_sel` is still unconfirmed, and `dir_thr_pos`/`dir_thr_neg` default to 0 (a hard sign test, no dead zone). See `redpitaya_fpga/docs/trig_logger.md`.
