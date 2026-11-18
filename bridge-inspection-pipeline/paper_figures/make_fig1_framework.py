"""Paper Figure 1: system framework for the bridge inspection pipeline."""

from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch


def main() -> None:
    fig, ax = plt.subplots(figsize=(11, 6.4))
    ax.set_xlim(0, 110)
    ax.set_ylim(0, 64)
    ax.axis("off")
    fig.patch.set_facecolor("white")
    ax.set_facecolor("white")

    def box(x, y, w, h, title, lines, face):
        patch = FancyBboxPatch(
            (x, y),
            w,
            h,
            boxstyle="round,pad=0.3,rounding_size=0.8",
            facecolor=face,
            edgecolor="#2C2C2C",
            linewidth=1.1,
            mutation_aspect=0.6,
        )
        ax.add_patch(patch)
        ax.text(
            x + w / 2,
            y + h - 1.15,
            title,
            ha="center",
            va="top",
            fontsize=12,
            color="#1A1A1A",
        )
        ax.text(
            x + w / 2,
            y + (h - 1.6) / 2,
            "\n".join(lines),
            ha="center",
            va="center",
            fontsize=9,
            color="#333333",
            linespacing=1.45,
        )

    def arrow(x1, y1, x2, y2):
        ax.annotate(
            "",
            xy=(x2, y2),
            xytext=(x1, y1),
            arrowprops={
                "arrowstyle": "-|>",
                "color": "#2C2C2C",
                "lw": 1.2,
                "shrinkA": 0,
                "shrinkB": 0,
            },
        )

    box(
        6, 50, 42, 11,
        "3DGS bridge model",
        ["Scaled bridge point cloud", "Cesium reference mesh"],
        "#F3F3F3",
    )
    box(
        62, 50, 42, 11,
        "Semantic corrosion",
        ["1,960 corrosion points", "26 damage regions"],
        "#F3F3F3",
    )
    box(
        6, 27, 42, 15,
        "M1  Registration",
        ["Coarse alignment and ICP", "Bridge placed in the Cesium frame"],
        "#D9E8F6",
    )
    box(
        62, 27, 42, 15,
        "M2  Georeferencing",
        ["Local coordinates to GPS", "Damage GeoJSON"],
        "#F8E3D8",
    )
    box(
        24, 12, 62, 11,
        "M3  Damage-weighted path planning",
        ["Weight map, sigma = 1.5 m", "Baseline, weighted, and priority paths"],
        "#E3F0D8",
    )
    box(
        24, 1.2, 62, 8.2,
        "M4  AirSim simulation",
        ["Fly the three inspection paths"],
        "#E6DFF5",
    )

    arrow(27, 50, 27, 42)
    arrow(83, 50, 83, 42)
    arrow(27, 27, 40, 23)
    arrow(83, 27, 70, 23)
    arrow(55, 12, 55, 9.4)

    fig.tight_layout(pad=0.4)
    out = Path(__file__).resolve().parent / "fig1_framework.png"
    fig.savefig(out, dpi=300, bbox_inches="tight", facecolor="white")
    plt.close(fig)
    print(out)


if __name__ == "__main__":
    main()
