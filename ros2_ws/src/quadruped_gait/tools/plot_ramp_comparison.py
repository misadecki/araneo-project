"""Porównanie chodu bez rampy i z rampą prędkości: start i zatrzymanie.

Użycie:
    python3 plot_ramp.py gait_walk_noramp.csv gait_walk_ramp.csv

Pliki CSV pochodzą z gait_generator_test (kolumny t, v_cmd, w_cmd, s_i, q1_i, q2_i).
Wynik: ramp.pdf. Kolumny: bez rampy | z rampą. Wiersze:
  1. kąt biodra q1 każdej nogi,
  2. największa prędkość kątowa biodra spośród nóg |dq1/dt| wraz z prędkością serwa z noty.
"""
import sys
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

plt.rcParams.update({"font.family": "serif", "mathtext.fontset": "cm", "font.size": 10})

LEGS = ("LF", "RF", "LB", "RB")
SERVO_DPS = 600.0      # MG90S: 60 deg / 0,1 s
MARGIN = 0.5           # zapas czasu przed startem i po zatrzymaniu nóg [s]


def first_segment(d):
    """Czas zadania ruchu (t0), zadania zatrzymania (t1) i kolejnego startu (t2)."""
    moving = (d.v_cmd != 0) | (d.w_cmd != 0)
    starts = d.t[moving & ~moving.shift(fill_value=False)]
    stops = d.t[~moving & moving.shift(fill_value=False)]
    t0 = starts.iloc[0]
    t1 = stops[stops > t0].iloc[0]
    later = starts[starts > t1]
    t2 = later.iloc[0] if len(later) else d.t.iloc[-1]
    return t0, t1, t2


def window(path):
    d = pd.read_csv(path)
    t0, t1, t2 = first_segment(d)
    # po zadaniu zatrzymania nogi jeszcze kończą kroki; szukamy chwili, gdy wszystkie stoją
    # (tylko do kolejnego startu, żeby nie łapać następnych segmentów)
    q1 = d[[f"q1_{i}" for i in range(len(LEGS))]].abs().max(axis=1)
    after = d[(d.t > t1) & (d.t < t2) & (q1 > 1e-9)]
    t_end = after.t.iloc[-1] if len(after) else t1
    w = d[(d.t >= t0 - MARGIN) & (d.t <= t_end + MARGIN)].copy()
    w["t"] -= t0                     # czas liczony od zadania prędkości
    return w, t1 - t0


def main(path_noramp, path_ramp):
    data = {"bez rampy": window(path_noramp), "z rampą": window(path_ramp)}
    fig, ax = plt.subplots(2, 2, sharex="col", sharey="row", figsize=(10, 5),
                           gridspec_kw={"width_ratios": [w.t.iloc[-1] - w.t.iloc[0]
                                                         for w, _ in data.values()]})

    for col, (title, (w, t_stop)) in enumerate(data.items()):
        rates = []
        for i, leg in enumerate(LEGS):
            q1_deg = np.degrees(w[f"q1_{i}"].to_numpy())
            ax[0, col].plot(w.t, q1_deg, label=leg)
            # różnica w przód: skok kąta w jednej próbce daje pełną prędkość dq/dt
            rates.append(np.abs(np.diff(q1_deg) / np.diff(w.t.to_numpy())))
        ax[1, col].plot(w.t.iloc[1:], np.max(rates, axis=0), color="k", lw=1)
        ax[1, col].axhline(SERVO_DPS, color="tab:red", ls=":", lw=1.2,
                           label="prędkość graniczna serwa MG90S")

        ax[0, col].set_title(title)
        ax[1, col].set_xlabel("czas od zadania prędkości $t$ [s]")
        for a in ax[:, col]:
            a.axvline(0, color="0.5", ls="--", lw=1)        # zadanie ruchu
            a.axvline(t_stop, color="0.5", ls="--", lw=1)   # zadanie zatrzymania
            a.grid(alpha=0.3)

    ax[0, 0].set_ylabel("$q_1$ [deg]")
    ax[1, 0].set_ylabel("$\\max_i |\\dot q_{1,i}|$ [deg/s]")
    ax[1, 1].legend(loc="upper right")

    handles, labels = ax[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels, ncol=4, loc="upper center", bbox_to_anchor=(0.5, 1.04))

    fig.tight_layout()
    fig.savefig("ramp.pdf", bbox_inches="tight")
    plt.show()


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(sys.argv[1], sys.argv[2])
