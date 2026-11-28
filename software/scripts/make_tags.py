"""Makes the printable AprilTags (tag36h11), one per A4 page, at their real size.

    .venv/bin/python software/scripts/make_tags.py          # -> docs/tags/apriltags_tag36h11.pdf

The black square is TAG_SIZE_CM (18 cm) with a 1.5 cm white margin: the cut piece is
21 x 21 cm, the width of an A4 sheet.  tag_size in config/social_nav.yaml must be the
same (0.18).  Print at 100 % ("actual size", no "fit to page") and check the 10 cm bar
and the black square with a ruler.
"""

from pathlib import Path

import cv2
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402

TAG_SIZE_CM = 18.0
MARGIN_CM = 1.5                                         # 18 + 2 x 1.5 = 21 cm
A4_CM = (21.0, 29.7)
TAGS = [
    (0, "Back of the person", "Espalda de la persona", "a ~0,30 m del suelo · lo ve la D415 (fase 1)"),
    (1, "Chest of the person", "Pecho de la persona", "a ~1,10 m del suelo · lo ve la C270 (fase 2)"),
    (2, "Start corner", "Esquina de partida", "en el rincón, a ~0,30-0,40 m del suelo, mirando a la diagonal"),
    (3, "Far corner", "Esquina de llegada", "en el rincón, a ~0,30-0,40 m del suelo, mirando a la diagonal"),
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
    full = TAG_SIZE_CM + 2 * MARGIN_CM                   # 21 cm: the whole width of the sheet
    with PdfPages(OUT) as pdf:
        for tag_id, _, name, where in TAGS:
            fig = plt.figure(figsize=(A4_CM[0] / 2.54, A4_CM[1] / 2.54))
            ax = fig.add_axes([0, 0, 1, 1])
            ax.set_xlim(0, A4_CM[0])
            ax.set_ylim(0, A4_CM[1])
            ax.axis("off")
            x0, y0 = (A4_CM[0] - full) / 2, 5.5
            ax.imshow(tag_with_margin(tag_id), cmap="gray", vmin=0, vmax=255, interpolation="nearest",
                      extent=[x0, x0 + full, y0, y0 + full])
            # grey cut lines above and below: the sides are the edges of the sheet
            for y in (y0, y0 + full):
                ax.plot([0, A4_CM[0]], [y, y], color="0.6", lw=0.6, ls="--")
            ax.text(A4_CM[0] / 2, 28.4, f"ID {tag_id} · {name}", ha="center", va="center", fontsize=20,
                    weight="bold")
            ax.text(A4_CM[0] / 2, 27.4, where, ha="center", va="center", fontsize=11)
            ax.text(A4_CM[0] / 2, 4.6, f"tag36h11 · cuadrado negro = {TAG_SIZE_CM:.0f} cm · pieza de {full:.0f} x {full:.0f} cm: "
                    "cortar solo por las dos líneas grises", ha="center", va="center", fontsize=9)
            ax.text(A4_CM[0] / 2, 3.8, "Imprimir al 100 % (tamaño real, sin «ajustar a la página»). "
                    "Verificar con regla:", ha="center", va="center", fontsize=9)
            bx = (A4_CM[0] - 10) / 2
            ax.plot([bx, bx + 10], [2.8, 2.8], color="k", lw=2)
            for k in range(11):
                ax.plot([bx + k, bx + k], [2.8, 3.1 if k % 5 else 3.3], color="k", lw=1)
            ax.text(A4_CM[0] / 2, 2.2, "esta barra mide 10 cm", ha="center", va="center", fontsize=9)
            pdf.savefig(fig)
            plt.close(fig)
    print(OUT)


if __name__ == "__main__":
    main()
