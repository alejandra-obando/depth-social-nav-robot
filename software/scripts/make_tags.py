"""Makes the printable AprilTags (tag36h11) on A4 sheets, at their real size.

    .venv/bin/python software/scripts/make_tags.py          # -> docs/tags/apriltags_todos_A4.pdf

| IDs   | where                                             | black square | parameter         |
|-------|---------------------------------------------------|--------------|-------------------|
| 0, 4  | back of the left / right calf (D415, phase 1)     | 8 cm         | back_tag_size     |
| 1, 5  | left / right of the chest (C270, phase 2)         | 12 cm        | chest_tag_size    |
| 2, 6  | start corner, left / right wall                   | 15 cm        | corner_tag_size   |
| 3, 7  | far corner, left / right wall                     | 15 cm        | corner_tag_size   |

"Left / right wall" as seen from the room looking into the corner.  15 cm is the largest
corner tag whose piece (with its margin) fits an A4 sheet with room for the printer margin.
Each tag has a white margin of one cell (1/8 of the black square) and a grey cut line.
The sizes must match config/social_nav.yaml.  Print at 100 % ("actual size", no "fit to
page") and check the 10 cm bar and the black squares with a ruler.
"""

from pathlib import Path

import cv2
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402

A4 = (21.0, 29.7)
BACK, CHEST, CORNER = 8.0, 12.0, 15.0          # black squares [cm]
CORNER_WHERE = "~30 cm del rincón, centro a ~0,40 m del suelo, mirando a la sala"
OUT = Path(__file__).resolve().parents[2] / "docs" / "tags" / "apriltags_todos_A4.pdf"


def tag_image(tag_id, cell_px=48):
    """The 8 x 8 black-bordered code with a one-cell white margin (10 x 10 cells)."""
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    img = cv2.aruco.generateImageMarker(d, tag_id, 8 * cell_px)
    return cv2.copyMakeBorder(img, cell_px, cell_px, cell_px, cell_px, cv2.BORDER_CONSTANT, value=255)


def new_page():
    fig = plt.figure(figsize=(A4[0] / 2.54, A4[1] / 2.54))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, A4[0])
    ax.set_ylim(0, A4[1])
    ax.axis("off")
    return fig, ax


def piece(ax, tag_id, size, y0, title, where):
    """Tag ``tag_id`` with a black square of ``size`` cm, centred, its lower edge at ``y0`` cm."""
    full = size * 10 / 8
    x0 = (A4[0] - full) / 2
    ax.imshow(tag_image(tag_id), cmap="gray", vmin=0, vmax=255, interpolation="nearest",
              extent=[x0, x0 + full, y0, y0 + full])
    ax.plot([x0, x0 + full, x0 + full, x0, x0], [y0, y0, y0 + full, y0 + full, y0], color="0.6", lw=0.6, ls="--")
    ax.text(A4[0] / 2, y0 + full + 1.3, f"ID {tag_id} · {title}", ha="center", va="center", fontsize=16,
            weight="bold")
    ax.text(A4[0] / 2, y0 + full + 0.5, f"{where} · cuadrado negro {size:g} cm · pieza {full:g} x {full:g} cm",
            ha="center", va="center", fontsize=8.5)


def footer(ax, y=2.6):
    ax.text(A4[0] / 2, y + 1.6, "tag36h11 · Imprimir al 100 % (tamaño real, sin «ajustar a la página») · "
            "cortar por la línea gris, sin cortar el margen blanco", ha="center", va="center", fontsize=8)
    bx = (A4[0] - 10) / 2
    ax.plot([bx, bx + 10], [y, y], color="k", lw=2)
    for k in range(11):
        ax.plot([bx + k, bx + k], [y, y + (0.25 if k % 5 else 0.4)], color="k", lw=1)
    ax.text(A4[0] / 2, y - 0.6, "verificar: esta barra mide 10 cm", ha="center", va="center", fontsize=8)


def main():
    OUT.parent.mkdir(parents=True, exist_ok=True)
    with PdfPages(OUT) as pdf:
        fig, ax = new_page()                                 # both calves on one sheet
        piece(ax, 0, BACK, 16.6, "Seguimiento · pantorrilla izquierda", "fase 1, atrás de la pierna, D415")
        piece(ax, 4, BACK, 4.8, "Seguimiento · pantorrilla derecha", "fase 1, atrás de la pierna, D415")
        footer(ax, 2.2)
        pdf.savefig(fig)
        plt.close(fig)
        pages = [(1, CHEST, 9.0, "Guía · pecho izquierdo", "fase 2, en el pecho, C270"),
                 (5, CHEST, 9.0, "Guía · pecho derecho", "fase 2, en el pecho, C270"),
                 (2, CORNER, 6.2, "Esquina de partida · pared izquierda", CORNER_WHERE),
                 (6, CORNER, 6.2, "Esquina de partida · pared derecha", CORNER_WHERE),
                 (3, CORNER, 6.2, "Esquina de llegada · pared izquierda", CORNER_WHERE),
                 (7, CORNER, 6.2, "Esquina de llegada · pared derecha", CORNER_WHERE)]
        for tag_id, size, y0, title, where in pages:
            fig, ax = new_page()
            piece(ax, tag_id, size, y0, title, where)
            if size == CORNER:
                ax.text(A4[0] / 2, 4.9, "izquierda / derecha: parado en la sala, mirando hacia el rincón",
                        ha="center", va="center", fontsize=9, style="italic")
            footer(ax)
            pdf.savefig(fig)
            plt.close(fig)
    print(OUT)


if __name__ == "__main__":
    main()
