import argparse
import math

import matplotlib.pyplot as plt
from utilities import FileReader


def _load(filename):
    headers, values = FileReader(filename).read_file()
    return headers, values


def _column(headers, values, name):
    idx = headers.index(name)
    return [row[idx] for row in values]


def kf_odom_comp(kf_file, odom_file):
    kf_headers, kf_values = _load(kf_file)
    od_headers, od_values = _load(odom_file)

    # Common time origin so both traces line up; stamps are in nanoseconds
    t0 = min(_column(kf_headers, kf_values, "stamp")[0],
             _column(od_headers, od_values, "stamp")[0])
    kf_t = [(s - t0) / 1e9 for s in _column(kf_headers, kf_values, "stamp")]
    od_t = [(s - t0) / 1e9 for s in _column(od_headers, od_values, "stamp")]

    kf_style = dict(color="tab:blue", linestyle="-", label="KF (robotPose)")
    od_style = dict(color="tab:orange", linestyle="--", label="odom")

    # ---- State space (x vs y) ----
    fig1, ax = plt.subplots(figsize=(7, 7))
    ax.plot(_column(kf_headers, kf_values, "kf_x"),
            _column(kf_headers, kf_values, "kf_y"), **kf_style)
    ax.plot(_column(od_headers, od_values, "kf_x"),
            _column(od_headers, od_values, "kf_y"), **od_style)
    ax.set_title("State space")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid()
    ax.legend()
    fig1.tight_layout()

    # ---- Individual states, one subplot per state ----
    states = [h for h in kf_headers if h != "stamp" and h in od_headers]
    ncols = 2
    nrows = math.ceil(len(states) / ncols)
    fig2, axes = plt.subplots(nrows, ncols, figsize=(14, 2.6 * nrows), sharex=True)
    axes = axes.flatten()

    for ax, name in zip(axes, states):
        ax.plot(kf_t, _column(kf_headers, kf_values, name), **kf_style)
        ax.plot(od_t, _column(od_headers, od_values, name), **od_style)
        ax.set_title(name)
        ax.grid()

    for ax in axes[len(states):]:
        ax.set_visible(False)
    for ax in axes[-ncols:]:
        ax.set_xlabel("time [s]")

    handles, labels = axes[0].get_legend_handles_labels()
    fig2.legend(handles, labels, loc="upper right")
    fig2.suptitle("Each individual state: KF vs odom")
    fig2.tight_layout(rect=(0, 0, 1, 0.96))

    plt.show()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Compare KF estimate (robotPose.csv) against odom (odom.csv).")
    parser.add_argument("--kf", required=True, help="Path to KF robotPose.csv")
    parser.add_argument("--odom", required=True, help="Path to odom.csv")
    args = parser.parse_args()

    kf_odom_comp(args.kf, args.odom)
