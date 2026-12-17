# Transducer and rotor characterization

Data and plotting code for two characterization figures of the paper:

- the electrical impedance of the four HIFU transducers of the submersible;
- the rotation speed of the ultrasound-driven gear rotor.

## Run

```powershell
pip install -r characterization/requirements.txt
python characterization/plot_hifu_impedance.py
python characterization/plot_rotor_speed.py
```

Each script reads from `data/` and writes PDF (vector) and 600 dpi PNG files to
`figures/`. The figures use Arial where it is installed.

## Contents

| Path | What it holds |
|---|---|
| `plot_hifu_impedance.py` | Impedance magnitude, phase, delivered power and Smith chart of the four transducers |
| `plot_rotor_speed.py` | Rotor speed against separation, focus offset and drive voltage |
| `plot_style.py` | Fonts, colors and paths shared by both scripts |
| `data/hifu_s11/` | One S11 sweep per transducer (`.csv`) with its acquisition record (`.json`) |
| `data/rotor_speed/` | Three tables of rotor speed in rpm, five repeats per condition |
| `figures/` | Output of the two scripts |

## Transducer impedance

**Measurement.** Reflection coefficient S11 of each transducer, 1 to 3 MHz in
4 kHz steps (501 points), 50 ohm reference, recorded on 20 November 2026 with a
JNCRadio VNA 3G. The CSV columns are `frequency_hz`, `s11_real`, `s11_imag`.
The acquisition record of each sweep marks the calibration as unverified and
the reference plane as unknown, so cable and lead effects may be included.

**Analysis.**

- Impedance: Z = Z0 (1 + S11) / (1 - S11), with Z0 = 50 ohm.
- Series resonance: the frequency of minimum |Z| below 2.5 MHz.
- Delivered power: the power a voltage source of output resistance Rs = 1 ohm
  puts into the transducer, proportional to Re(Z) / |Z + Rs|^2, normalized to
  each transducer's own maximum. Rs is `SOURCE_OHM` in the script.
- Bold curves are smoothed with a Savitzky-Golay filter (21 points = 80 kHz,
  order 2). The faint curves behind them are the raw sweeps.

**Result.** Series resonances at 1.668, 1.748, 1.704 and 1.732 MHz for
transducers T1 to T4.

## Rotor speed

Each table has one row per condition: the swept variable, a `series` name and
five repeated speed measurements in rpm (`rpm_1` to `rpm_5`). The script plots
the mean and sample standard deviation, converted to rad/s.

| File | Swept variable | Series |
|---|---|---|
| `speed_vs_separation.csv` | transducer-rotor separation `L_mm` | `high_drive`, `low_drive` |
| `speed_vs_offset.csv` | lateral focus offset `offset_mm` (the sign sets the rotation sense) | `high_drive`, `low_drive` |
| `speed_vs_voltage.csv` | drive voltage `voltage_vpp` | `one_hifu`, `one_hifu_bearing`, `two_hifus` |

`high_drive` and `low_drive` are labelled 45 and 15 Vpp in the figures; the
labels are set in `DRIVE_LABELS` in `plot_rotor_speed.py`.
