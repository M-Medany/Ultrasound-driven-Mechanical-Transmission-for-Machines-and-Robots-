"""Rotation speed of the ultrasound-driven gear rotor.

Reads the three tables in data/rotor_speed/ (speed in rpm, five repeats per
condition) and writes to figures/:

  fig_rotor_speed_L        speed vs transducer-rotor separation L
  fig_rotor_speed_offset   speed vs lateral focus offset (sign = rotation sense)
  fig_rotor_speed_voltage  speed vs drive voltage, three configurations

Points are the mean of the five repeats and error bars the sample standard
deviation, converted from rpm to rad/s.

Run:  python plot_rotor_speed.py
"""

import csv

import matplotlib.pyplot as plt
import numpy as np

from plot_style import BLACK, BLUE, CRIMSON, DATA, MM, apply_style, save

RPM = 2 * np.pi / 60  # rpm -> rad/s

# Legend text for the two drive levels of the separation and offset sweeps.
DRIVE_LABELS = {"high_drive": "45 $V_\\mathrm{PP}$", "low_drive": "15 $V_\\mathrm{PP}$"}

# wide panels (speed vs L, speed vs offset) and the squarer voltage panel
WIDE = dict(size=(88 * MM, 36 * MM), aspect=0.35, label=12.5, tick=12, text=11,
            margins=dict(left=0.155, right=0.975, top=0.95, bottom=0.33))
TALL = dict(size=(62 * MM, 48 * MM), aspect=0.72, label=9, tick=8.5, text=7.5,
            margins=dict(left=0.19, right=0.965, top=0.955, bottom=0.22))


def load_table(name):
    """Return {series: (x, rpm[n_conditions, n_repeats])} from one CSV."""
    with (DATA / "rotor_speed" / name).open(newline="", encoding="utf-8") as stream:
        reader = csv.reader(stream)
        next(reader)
        rows = list(reader)
    out = {}
    for series in dict.fromkeys(r[1] for r in rows):
        sel = [r for r in rows if r[1] == series]
        out[series] = (np.array([float(r[0]) for r in sel]),
                       np.array([[float(v) for v in r[2:]] for r in sel]))
    return out


def panel(spec):
    fig, ax = plt.subplots(figsize=spec["size"], gridspec_kw=spec["margins"])
    ax.set_box_aspect(spec["aspect"])
    return fig, ax


def series(ax, x, rpm, color, marker, label=None):
    ax.errorbar(x, rpm.mean(axis=1) * RPM, yerr=rpm.std(axis=1, ddof=1) * RPM,
                color=color, lw=1.7, marker=marker, ms=4.2, mfc=color, mec="white",
                mew=0.45, capsize=2.0, capthick=1.0, elinewidth=1.0, label=label)


def label_axes(ax, spec, xlabel):
    ax.set_xlabel(xlabel, labelpad=1.5, fontsize=spec["label"])
    ax.set_ylabel("$\\omega$ (rad s$^{-1}$)", labelpad=1, fontsize=spec["label"])
    ax.tick_params(labelsize=spec["tick"])


def figure_separation():
    data = load_table("speed_vs_separation.csv")
    fig, ax = panel(WIDE)
    series(ax, *data["high_drive"], CRIMSON, "o", DRIVE_LABELS["high_drive"])
    series(ax, *data["low_drive"], BLACK, "s", DRIVE_LABELS["low_drive"])
    label_axes(ax, WIDE, "$L$ (mm)")
    ax.set_xticks([10, 20, 30, 40])
    ax.set_ylim(0, 64)
    ax.set_yticks([0, 25, 50])
    ax.legend(frameon=False, loc="upper left", ncol=2, borderpad=0.1, handlelength=1.3,
              handletextpad=0.4, columnspacing=1.2, fontsize=WIDE["text"])
    save(fig, "fig_rotor_speed_L")


def figure_offset():
    data = load_table("speed_vs_offset.csv")
    fig, ax = panel(WIDE)
    series(ax, *data["high_drive"], CRIMSON, "o", DRIVE_LABELS["high_drive"])
    series(ax, *data["low_drive"], BLACK, "s", DRIVE_LABELS["low_drive"])
    ax.axvline(0, color="0.7", lw=0.7, ls=(0, (4, 3)), zorder=0)
    label_axes(ax, WIDE, "Offset (mm)")
    ax.set_xticks([-6, -3, 0, 3, 6])
    ax.set_ylim(0, 52)
    ax.set_yticks([0, 25, 50])
    for x, text in ((0.26, "CCW"), (0.74, "CW")):
        ax.text(x, 0.09, text, transform=ax.transAxes, fontsize=WIDE["text"],
                color="0.35", ha="center")
    save(fig, "fig_rotor_speed_offset")


def figure_voltage():
    data = load_table("speed_vs_voltage.csv")
    fig, ax = panel(TALL)
    series(ax, *data["two_hifus"], CRIMSON, "o", "Two HIFUs")
    series(ax, *data["one_hifu_bearing"], BLACK, "s", "One HIFU + bearing")
    series(ax, *data["one_hifu"], BLUE, "^", "One HIFU")
    label_axes(ax, TALL, "Voltage ($V_\\mathrm{PP}$)")
    ax.set_xticks([0, 15, 30, 45])
    ax.set_ylim(0, 112)
    ax.set_yticks([0, 25, 50, 75, 100])
    ax.legend(frameon=False, loc="lower right", borderpad=0.2, handlelength=1.2,
              handletextpad=0.4, labelspacing=0.25, borderaxespad=0.1,
              fontsize=TALL["text"])
    save(fig, "fig_rotor_speed_voltage")


def main():
    apply_style()
    figure_separation()
    figure_offset()
    figure_voltage()


if __name__ == "__main__":
    main()
