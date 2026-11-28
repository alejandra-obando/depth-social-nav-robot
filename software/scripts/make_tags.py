"""Makes the printable AprilTags (tag36h11), one per A3 page, at their real size.

    .venv/bin/python software/scripts/make_tags.py          # -> docs/tags/apriltags_tag36h11.pdf

The black square is TAG_SIZE_CM (21 cm) with a white margin of one cell (21/8 cm)
around it: the cut piece is 26.25 x 26.25 cm, on an A3 sheet.  tag_size in
config/social_nav.yaml must be the same (0.21).  Print at 100 % ("actual size", no "fit to page") and check the 10 cm bar
and the black square with a ruler.
"""

from pathlib import Path

import cv2
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402

TAG_SIZE_CM = 21.0
MARGIN_CM = TAG_SIZE_CM / 8                             # one cell, as in the simulation
PAGE_CM = (29.7, 42.0)                                  # A3
TAGS = [
    (0, "Back of the person", "Espalda de la persona", "a ~0,30 m del suelo · lo ve la D415 (fase 1)"),
    (1, "Chest of the person", "Pecho de la persona", "a ~1,10 m del suelo · lo ve la C270 (fase 2)"),
    (2, "Start corner", "Esquina de partida", "cartón atravesado en el rincón, mirando a la diagonal, centro a ~0,30 m del suelo"),
    (3, "Far corner", "Esquina de llegada", "cartón atravesado en el rincón, mirando a la diagonal, centro a ~0,30 m del suelo"),
]
OUT = Path(__file__).resolve().parents[2] / "docs" / "tags" / "apriltags_tag36h11.pdf"


def tag_with_margin(tag_id, cell_px=48):
    """The 8 x 8 black-bordered code with a white margin of MARGIN_CM around it."""
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    img = cv2.aruco.generateImageMarker(d, tag_id, 8 * cell_px)
    m = round(MARGIN_CM / TAG_SIZE_CM * 8 * cell_px)
    return cv2.copyMakeBorder(img, m, m, m, m, cv2.BORDER_CONSTANT, value=255)


def main():
    OUT.parent.mkdir(parents=True, exist_ok=True)
    full = TAG_SIZE_CM + 2 * MARGIN_CM                   # 26.25 cm with the white margin
    with PdfPages(OUT) as pdf:
        for tag_id, _, name, where in TAGS:
            fig = plt.figure(figsize=(PAGE_CM[0] / 2.54, PAGE_CM[1] / 2.54))
            ax = fig.add_axes([0, 0, 1, 1])
            ax.set_xlim(0, PAGE_CM[0])
            ax.set_ylim(0, PAGE_CM[1])
            ax.axis("off")
            x0, y0 = (PAGE_CM[0] - full) / 2, 9.0
            ax.imshow(tag_with_margin(tag_id), cmap="gray", vmin=0, vmax=255, interpolation="nearest",
                      extent=[x0, x0 + full, y0, y0 + full])
            # grey cut line around the white margin
            ax.plot([x0, x0 + full, x0 + full, x0, x0], [y0, y0, y0 + full, y0 + full, y0],
                    color="0.6", lw=0.6, ls="--")
            ax.text(PAGE_CM[0] / 2, 39.5, f"ID {tag_id} · {name}", ha="center", va="center", fontsize=28,
                    weight="bold")
            ax.text(PAGE_CM[0] / 2, 38.2, where, ha="center", va="center", fontsize=15)
            ax.text(PAGE_CM[0] / 2, 7.4, f"tag36h11 · cuadrado negro = {TAG_SIZE_CM:.0f} cm · pieza de {full:.2f} x {full:.2f} cm: "
                    "cortar por la línea gris (no cortar el margen blanco)", ha="center", va="center", fontsize=12)
            ax.text(PAGE_CM[0] / 2, 6.4, "Imprimir al 100 % (tamaño real, sin «ajustar a la página»). "
                    "Verificar con regla:", ha="center", va="center", fontsize=12)
            bx = (PAGE_CM[0] - 10) / 2
            ax.plot([bx, bx + 10], [5.0, 5.0], color="k", lw=2)
            for k in range(11):
                ax.plot([bx + k, bx + k], [5.0, 5.3 if k % 5 else 5.5], color="k", lw=1)
            ax.text(PAGE_CM[0] / 2, 4.3, "esta barra mide 10 cm", ha="center", va="center", fontsize=12)
            pdf.savefig(fig)
            plt.close(fig)
    print(OUT)


if __name__ == "__main__":
    main()
