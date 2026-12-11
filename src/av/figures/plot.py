"""Bonus trình bày: vẽ CTE theo trễ actuator từ results/*.csv.

Chạy: cd src/av && .venv/Scripts/python.exe figures/plot.py
Đọc  : results/delay_sweep.csv, results/eval.csv (chỉ đọc, bằng thư viện csv)
Ghi  : figures/cte_vs_delay.png, figures/eval_vs_delay.png
"""
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = Path(__file__).resolve().parent          # .../src/av/figures
RES_DIR = HERE.parent / "results"
CTE_LIMIT = 0.30                                # m, ngưỡng chất lượng (run_lab.QUALITY["cte_rms"])


def num(s, default=None):
    """Chuỗi CSV -> float; ô rỗng / không đọc được -> default."""
    try:
        return float(s)
    except (TypeError, ValueError):
        return default


def flag(s):
    """Cột bool trong CSV được ghi 1/0 (hoặc True/False); rỗng = False."""
    if s is None:
        return False
    s = str(s).strip().lower()
    if s in ("true", "yes"):
        return True
    v = num(s, 0.0)
    return bool(v)


def read_rows(name):
    path = RES_DIR / f"{name}.csv"
    if not path.exists():
        print(f"[plot] thiếu {path.name}, bỏ qua")
        return []
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


# ---------------------------------------------------------------- hình 1
def plot_delay_sweep():
    rows = read_rows("delay_sweep")
    if not rows:
        return
    speeds = sorted({num(r["v_set"]) for r in rows if num(r["v_set"]) is not None})

    # (kind, có bù trễ?) -> nhãn / kiểu đường. comp_delay rỗng hoặc 0 = không bù trễ.
    def series_key(r):
        return r["kind"], (num(r.get("comp_delay"), 0.0) or 0.0) > 0

    style = {
        ("pure_pursuit", False): ("pure_pursuit", "C0", "o", "-"),
        ("stanley", False): ("stanley", "C1", "s", "-"),
        ("mpc", False): ("MPC (không bù trễ)", "C2", "^", "--"),
        ("mpc", True): ("MPC (bù trễ = τ)", "C3", "v", "-"),
    }
    keys = [k for k in style if any(series_key(r) == k for r in rows)]
    extra = sorted({series_key(r) for r in rows} - set(style), key=str)   # luật lạ, nếu có
    for k in extra:
        style[k] = (k[0] + (" +bù trễ" if k[1] else ""), None, "D", "-")
        keys.append(k)

    fig, axes = plt.subplots(1, len(speeds), figsize=(5.0 * len(speeds), 4.4), sharey=True, squeeze=False)
    axes = axes[0]
    failed_label_done = False
    for ax, v in zip(axes, speeds):
        for k in keys:
            label, color, marker, ls = style[k]
            sub = sorted((r for r in rows if num(r["v_set"]) == v and series_key(r) == k),
                         key=lambda r: num(r["delay"], 0.0))
            if not sub:
                continue
            x = [num(r["delay"], 0.0) for r in sub]
            y = [num(r["cte_rms"]) for r in sub]
            ok = [flag(r["completed"]) for r in sub]
            # đường nối mọi điểm có CTE; lượt hoàn thành = marker đặc
            px = [a for a, b in zip(x, y) if b is not None and b > 0]
            py = [b for b in y if b is not None and b > 0]
            line, = ax.plot(px, py, ls=ls, color=color, lw=1.4, label=label)
            c = line.get_color()
            ax.plot([a for a, b, o in zip(x, y, ok) if o and b is not None and b > 0],
                    [b for b, o in zip(y, ok) if o and b is not None and b > 0],
                    ls="", marker=marker, color=c, ms=6)
            # lượt không hoàn thành: dấu x đỏ (tại CTE nếu có, nếu không thì sát mép trên)
            bad_pts = [(a, b) for a, b, o in zip(x, y, ok) if not o and b is not None and b > 0]
            bad_nocte = [a for a, b, o in zip(x, y, ok) if not o and (b is None or b <= 0)]
            lab = "không hoàn thành (off_road/...)" if not failed_label_done else None
            if bad_pts:
                ax.plot([p[0] for p in bad_pts], [p[1] for p in bad_pts], ls="", marker="x", color="red",
                        ms=11, mew=2.2, label=lab)
                failed_label_done = failed_label_done or lab is not None
                lab = None
            if bad_nocte:
                ax.plot(bad_nocte, [0.97] * len(bad_nocte), ls="", marker="x", color="red", ms=11, mew=2.2,
                        transform=ax.get_xaxis_transform(), label=lab)
                failed_label_done = failed_label_done or lab is not None
        ax.axhline(CTE_LIMIT, color="gray", ls=":", lw=1.2, label=f"ngưỡng {CTE_LIMIT:.2f} m")
        ax.set_yscale("log")
        ax.set_title(f"v_set = {v:g} m/s")
        ax.set_xlabel("trễ actuator τ (s)")
        ax.grid(True, which="both", alpha=0.3)
    axes[0].set_ylabel("CTE rms (m), thang log")
    # legend: gom nhãn không trùng từ mọi subplot
    handles, labels = {}, {}
    for ax in axes:
        for h, l in zip(*ax.get_legend_handles_labels()):
            labels.setdefault(l, l)
            handles.setdefault(l, h)
    axes[-1].legend(handles.values(), labels.values(), fontsize=8, loc="best")
    fig.suptitle("Thí nghiệm A: CTE rms theo trễ actuator (đường không xe khác; x đỏ = lượt không hoàn thành)")
    fig.tight_layout()
    out = HERE / "cte_vs_delay.png"
    fig.savefig(out, dpi=150)
    plt.close(fig)
    print(f"[plot] đã ghi {out.name}")


# ---------------------------------------------------------------- hình 2
def plot_eval():
    rows = read_rows("eval")
    if not rows:
        return
    fig, ax = plt.subplots(figsize=(7.2, 4.6))
    delays = sorted({num(r["delay"], 0.0) for r in rows})
    styles = {False: ("không safety", "C0", "o", "-"), True: ("có safety_filter", "C3", "s", "--")}
    for safety, (label, color, marker, ls) in styles.items():
        sub_all = [r for r in rows if flag(r.get("safety")) == safety]
        if not sub_all:
            continue
        xs, ys, notes = [], [], []
        for d in delays:
            grp = [r for r in sub_all if num(r["delay"], 0.0) == d]
            if not grp:
                continue
            done = [r for r in grp if flag(r["completed"]) and num(r["cte_rms"]) is not None]
            note = f"{len(done)}/{len(grp)}"
            if done:
                xs.append(d)
                ys.append(float(np.median([num(r["cte_rms"]) for r in done])))
                notes.append(note)
            else:   # không lượt nào hoàn thành: đánh dấu x sát đáy trục
                ax.plot([d], [0.02], ls="", marker="x", color="red", ms=11, mew=2.2,
                        transform=ax.get_xaxis_transform())
                ax.annotate(note, (d, 0.02), xycoords=ax.get_xaxis_transform(), textcoords="offset points",
                            xytext=(0, 9), ha="center", fontsize=8, color=color)
        ax.plot(xs, ys, ls=ls, color=color, marker=marker, ms=6, lw=1.6, label=label)
        dy = 7 if not safety else -13   # tránh chồng chú thích giữa hai đường
        for x, y, n in zip(xs, ys, notes):
            ax.annotate(n, (x, y), textcoords="offset points", xytext=(0, dy), ha="center", fontsize=8,
                        color=color)
    ax.axhline(CTE_LIMIT, color="gray", ls=":", lw=1.2, label=f"ngưỡng {CTE_LIMIT:.2f} m")
    ax.set_xlabel("trễ actuator τ (s)")
    ax.set_ylabel("CTE rms trung vị trên các seed hoàn thành (m)")
    ax.set_title("Thí nghiệm B (eval): CTE rms theo trễ actuator\n"
                 "(chú thích = số lượt hoàn thành / tổng seed)", fontsize=10)
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=9, loc="best")
    fig.tight_layout()
    out = HERE / "eval_vs_delay.png"
    fig.savefig(out, dpi=150)
    plt.close(fig)
    print(f"[plot] đã ghi {out.name}")


if __name__ == "__main__":
    plot_delay_sweep()
    plot_eval()
