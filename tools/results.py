"""Charts and tables from docs/trials.json, which holds the output of ``trials faults``, ``camera`` and ``vision``."""
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

DOCS = Path(__file__).resolve().parents[1] / "docs"
COLOURS = {"script": "#8a949e", "restart": "#eb6834", "recover": "#2a78d6"}


def chart(rows, name, height):
    conditions = list(dict.fromkeys(r["condition"] for r in rows))
    value = {(r["condition"], r["strategy"]): r for r in rows}
    fig, ax = plt.subplots(figsize=(9, height), dpi=180)
    for j, (strategy, colour) in enumerate(COLOURS.items()):
        for i, c in enumerate(conditions):
            share = 100 * value[c, strategy]["complete"] / value[c, strategy]["trials"]
            y = i + (j - 1) * .27
            ax.barh(y, share, .23, color=colour, label=strategy if i == 0 else None)
            ax.text(share + 1, y, f"{share:.1f}", va="center", fontsize=9, color="#1f2328")
    ax.set_yticks(range(len(conditions)), conditions, fontsize=11, color="#1f2328")
    ax.invert_yaxis()
    ax.set_xlim(0, 108)
    ax.set_xlabel("runs with all three parts in place [%]", color="#59636e")
    ax.tick_params(length=0, colors="#59636e")
    ax.spines[:].set_visible(False)
    ax.legend(ncol=3, frameon=False, loc="lower center", bbox_to_anchor=(.5, 1), fontsize=11)
    fig.tight_layout()
    fig.savefig(DOCS / name, facecolor="white")
    print("| | script | restart | recover |\n| --- | --- | --- | --- |")
    for c in conditions:
        cells = [value[c, s] for s in COLOURS]
        print(f"| {c} | " + " | ".join(f"{100 * r['complete'] / r['trials']:.1f} % · {r['median_time']:.0f} s"
                                        for r in cells) + " |")


def main():
    results = json.loads((DOCS / "trials.json").read_text())
    chart(results["faults"], "trials.png", 5.2)
    print()
    chart(results["camera"], "trials_camera.png", 4)


if __name__ == "__main__":
    main()
