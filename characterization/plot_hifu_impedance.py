"""Electrical characterization of the four HIFU transducers of the submersible.

Reads the S11 sweeps in data/hifu_s11/ (vector network analyzer, 1-3 MHz,
50 ohm reference) and writes to figures/:

  fig_hifu_characterization   four panels: |Z|, phase, delivered power, Smith chart
  fig_hifu_panel_impedance    the same panels as standalone files, for placement
  fig_hifu_panel_phase        inside a larger figure
  fig_hifu_panel_power
  fig_hifu_panel_smith

Impedance is Z = Z0 (1 + S11) / (1 - S11). Delivered power is the power a
voltage source with output resistance SOURCE_OHM puts into the transducer,
P ~ Re(Z) / |Z + Rs|^2, normalized to each transducer's maximum. Bold curves
are Savitzky-Golay smoothed (21 points = 80 kHz, order 2); the faint curves
behind them are the raw sweeps.

Run:  python plot_hifu_impedance.py
"""

import csv
import json

import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import savgol_filter

from plot_style import AMBER, BLACK, BLUE, CRIMSON, DATA, MM, apply_style, save

SOURCE_OHM = 1.0  # output resistance of the drive amplifier
COLORS = [BLACK, CRIMSON, BLUE, AMBER]
MARKERS = ["o", "s", "^", "D"]
XLIM = (1.25, 2.25)
SMOOTH = dict(window_length=21, polyorder=2)


def load_sweep(csv_path):
    """Return frequency (Hz), complex S11 and the metadata sidecar of one sweep."""
    sidecar = csv_path.with_suffix(".json")
    meta = json.loads(sidecar.read_text(encoding="utf-8")) if sidecar.exists() else {}
    with csv_path.open(newline="", encoding="utf-8-sig") as stream:
        rows = list(csv.DictReader(stream))
    f = np.array([float(r["frequency_hz"]) for r in rows])
    s11 = np.array([complex(float(r["s11_real"]), float(r["s11_imag"])) for r in rows])
    return f, s11, meta


def load_transducers():
    """One dict per transducer: name, f (MHz), S11, Z, series-resonance index, style."""
    out = []
    paths = sorted((DATA / "hifu_s11").glob("hardware_s11_HIFU_DRONE_*.csv"))
    for path, color, marker in zip(paths, COLORS, MARKERS):
        f_hz, s11, meta = load_sweep(path)
        z0 = float(meta.get("reference_impedance_ohm", 50.0))
        z = z0 * (1 + s11) / (1 - s11)
        f = f_hz / 1e6
        # series resonance: |Z| minimum below the 2.7-2.9 MHz overtone
        i_fs = int(np.nanargmin(np.where(f < 2.5, np.abs(z), np.inf)))
        name = meta.get("pzt_identifier", path.stem).replace("HIFU_DRONE_", "T")
        out.append(dict(name=name, f=f, s11=s11, z=z, i_fs=i_fs, color=color, marker=marker))
    return out


def delivered_power_percent(z):
    p = z.real / np.abs(z + SOURCE_OHM) ** 2
    return 100 * p / np.nanmax(p)


def marks(j, t, ms):
    return dict(marker=t["marker"], markevery=(7 + 14 * j, 56), ms=ms,
                mfc=t["color"], mec="white", mew=0.4)


def draw_impedance(ax, ts, lw, ms):
    for j, t in enumerate(ts):
        mag = np.abs(t["z"])
        ax.semilogy(t["f"], mag, color=t["color"], lw=0.6, alpha=0.25)
        ax.semilogy(t["f"], 10 ** savgol_filter(np.log10(mag), **SMOOTH),
                    color=t["color"], lw=lw, **marks(j, t, ms))
        ax.plot(t["f"][t["i_fs"]], mag[t["i_fs"]], "o", color=t["color"], ms=ms + 1,
                mec="white", mew=0.5, zorder=5)
    ax.set_ylabel(r"$|Z|$ ($\Omega$)", labelpad=1)
    ax.set_ylim(5, 400)
    ax.set_yticks([10, 100], ["10", "100"])


def draw_phase(ax, ts, lw, ms):
    for j, t in enumerate(ts):
        phase = np.angle(t["z"], deg=True)
        ax.plot(t["f"], phase, color=t["color"], lw=0.6, alpha=0.25)
        ax.plot(t["f"], savgol_filter(phase, **SMOOTH), color=t["color"], lw=lw,
                **marks(j, t, ms))
    ax.set_ylabel(r"Phase of $Z$ (deg)", labelpad=0)
    ax.set_ylim(-100, 100)
    ax.set_yticks([-90, -45, 0, 45, 90])
    ax.axhline(0, color="0.75", lw=0.5, zorder=0)


def draw_power(ax, ts, lw, ms):
    for j, t in enumerate(ts):
        p = delivered_power_percent(t["z"])
        ax.plot(t["f"], p, color=t["color"], lw=0.6, alpha=0.25)
        ax.plot(t["f"], savgol_filter(p, **SMOOTH), color=t["color"], lw=lw,
                **marks(j, t, ms))
    ax.set_ylim(0, 105)
    ax.set_yticks([0, 25, 50, 75, 100])


def draw_smith(ax, ts, lw, ms):
    ax.set_aspect("equal")
    ax.axis("off")
    theta = np.linspace(0, 2 * np.pi, 361)
    ax.plot(np.cos(theta), np.sin(theta), color="0.55", lw=0.6)
    react = np.linspace(-40, 40, 2000)
    resist = np.linspace(0, 60, 1200)
    for r in (0.2, 0.5, 1, 2, 5):
        g = (r + 1j * react - 1) / (r + 1j * react + 1)
        ax.plot(g.real, g.imag, color="0.88", lw=0.4, zorder=0)
    for x in (-2, -1, -0.5, 0, 0.5, 1, 2):
        g = (resist + 1j * x - 1) / (resist + 1j * x + 1)
        ax.plot(g.real, g.imag, color="0.88", lw=0.4, zorder=0)
    ax.plot(0, 0, "+", color="0.45", ms=5, mew=0.8)
    for t in ts:
        g = t["s11"]
        ax.plot(g.real, g.imag, color=t["color"], lw=lw - 0.2)
        ax.plot(g[t["i_fs"]].real, g[t["i_fs"]].imag, "o", color=t["color"], ms=ms + 1,
                mec="white", mew=0.4, zorder=5)


def frequency_axis(ax, band, ticks):
    ax.axvspan(*band, color="0.90", zorder=0, lw=0)  # spread of the series resonances
    ax.set_xlim(*XLIM)
    ax.set_xticks(ticks)


def resonance_key(ax, ts, x_marker, x_text, y0, ratio, ms, fontsize, unit):
    for i, t in enumerate(ts):
        y = y0 / ratio ** i
        ax.plot([x_marker], [y * 1.02], marker=t["marker"], ms=ms, color=t["color"],
                mec="white", mew=0.4, clip_on=False)
        ax.text(x_text, y, f"{t['name']}: {t['f'][t['i_fs']]:.3f}{unit}",
                fontsize=fontsize, color=t["color"], va="center")


def figure_combined(ts, band):
    lw, ms = 1.3, 3.2
    fig, axs = plt.subplots(
        2, 2, figsize=(183 * MM, 132 * MM),
        gridspec_kw=dict(hspace=0.40, wspace=0.26, height_ratios=[1, 1.38],
                         left=0.065, right=0.985, top=0.955, bottom=0.085),
    )
    (ax_z, ax_ph), (ax_p, ax_sm) = axs
    draw_impedance(ax_z, ts, lw, ms)
    draw_phase(ax_ph, ts, lw, ms)
    draw_power(ax_p, ts, lw, ms)
    for ax in (ax_z, ax_ph, ax_p):
        frequency_axis(ax, band, [1.25, 1.5, 1.75, 2.0, 2.25])
    resonance_key(ax_z, ts, 1.28, 1.31, 300, 1.45, ms, 7.2, " MHz")
    ax_z.text(np.mean(band), 310, r"$f_\mathrm{s}$", ha="center", fontsize=8)
    ax_z.text(2.165, 240, r"$f_\mathrm{p}$", ha="center", fontsize=8)
    ax_ph.text(1.28, 62, "inductive", fontsize=7, color="0.35")
    ax_ph.text(1.33, -55, "capacitive", fontsize=7, color="0.35")
    ax_p.set_ylabel("Delivered power (% of max.)")
    ax_p.set_xlabel("Frequency (MHz)")
    draw_smith(ax_sm, ts, lw, ms)
    ax_sm.text(1.05, -0.10, "open", fontsize=6.5, color="0.4")
    ax_sm.text(-1.42, -0.98, "dots: $f_\\mathrm{s}$   +: 50 $\\Omega$", fontsize=6.5,
               color="0.4")
    ax_sm.set_xlim(-1.45, 1.42)
    ax_sm.set_ylim(-1.03, 1.03)
    box = ax_sm.get_position()  # let the Smith chart overfill its grid cell slightly
    ax_sm.set_position([box.x0 - 0.04 * box.width, box.y0 - 0.05 * box.height,
                        box.width * 1.10, box.height * 1.10])
    for ax, letter in ((ax_z, "a"), (ax_ph, "b"), (ax_p, "c"), (ax_sm, "d")):
        ax.text(-0.14, 1.06, letter, transform=ax.transAxes, fontsize=9,
                fontweight="bold", va="top")
    save(fig, "fig_hifu_characterization")


def figures_standalone(ts, band):
    """Each panel alone (about 46 x 44 mm), without panel letters."""
    lw, ms = 1.1, 2.8
    size = (46 * MM, 44 * MM)
    margins = dict(left=0.235, right=0.945, top=0.97, bottom=0.21)

    def panel():
        fig, ax = plt.subplots(figsize=size, gridspec_kw=margins)
        ax.set_box_aspect(1)
        return fig, ax

    def finish(fig, ax, stem):
        frequency_axis(ax, band, [1.25, 1.75, 2.25])
        ax.set_xlabel("Frequency (MHz)", labelpad=1.5)
        save(fig, stem)

    fig, ax = panel()
    draw_impedance(ax, ts, lw, ms)
    resonance_key(ax, ts, 1.30, 1.355, 290, 1.55, ms, 7, "")
    finish(fig, ax, "fig_hifu_panel_impedance")

    fig, ax = panel()
    draw_phase(ax, ts, lw, ms)
    finish(fig, ax, "fig_hifu_panel_phase")

    fig, ax = panel()
    draw_power(ax, ts, lw, ms)
    ax.set_ylabel("Delivered power (%)", labelpad=1)
    finish(fig, ax, "fig_hifu_panel_power")

    fig, ax = plt.subplots(figsize=(50 * MM, 50 * MM),
                           gridspec_kw=dict(left=0.02, right=0.98, top=0.98, bottom=0.10))
    draw_smith(ax, ts, lw, ms)
    ax.text(0, -1.18, "dots: $f_\\mathrm{s}$ · +: 50 $\\Omega$", fontsize=7, color="0.4",
            ha="center")
    ax.set_xlim(-1.1, 1.1)
    ax.set_ylim(-1.14, 1.06)
    save(fig, "fig_hifu_panel_smith")


def main():
    apply_style()
    ts = load_transducers()
    if len(ts) != 4:
        raise SystemExit(f"expected 4 sweeps in {DATA / 'hifu_s11'}, found {len(ts)}")
    fs = [t["f"][t["i_fs"]] for t in ts]
    band = (min(fs) - 0.01, max(fs) + 0.01)
    for t, f in zip(ts, fs):
        z = t["z"][t["i_fs"]]
        print(f"{t['name']}: series resonance {f:.3f} MHz, Z = {z.real:.1f}{z.imag:+.1f}j ohm")
    figure_combined(ts, band)
    figures_standalone(ts, band)


if __name__ == "__main__":
    main()
