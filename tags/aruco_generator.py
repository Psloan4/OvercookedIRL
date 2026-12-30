"""Make a 3D-printable ArUco tag as two OpenSCAD files, one per colour.

    python tags/aruco_generator.py --tag 11
    python tags/aruco_generator.py --tag 11 --show     # also preview it

Writes aruco_<tag>_<size>x<size>_white.scad and ..._black.scad to this folder.
Open them in OpenSCAD to export STLs. The game reads 4x4 tags; which number is
which food is set by IDS in GameFramework/config.py.

Modified from https://parth3d.co.uk/3d-printing-aruco-tags-with-python-and-openscad
"""

import argparse
import os

import numpy as np
import cv2

def getTagArray(num, tsz):
    # DICT_MXM_N
    # M is number of blocks 4 ... 7
    # N is number os possible tags 50, 100, 250 or 1000
    if tsz == 4:
        dict = cv2.aruco.DICT_4X4_50
    elif tsz == 5:
        dict = cv2.aruco.DICT_5X5_50
    elif tsz == 6:
        dict = cv2.aruco.DICT_6X6_50
    elif tsz == 7:
        dict = cv2.aruco.DICT_7X7_50
    else:
        return False
    tags = cv2.aruco.getPredefinedDictionary(dict)
    pixels = tsz + 2 * 1 # Tag plus border pixels
    tag = np.zeros((pixels, pixels, 1), dtype="uint8")
    # cv2.aruco.drawMarker(tags, num, pixels, tag, 1) # 1 is border pixels
    cv2.aruco.generateImageMarker(tags, num, pixels, tag, 1)
    return tag

def makeCubeScad(dx, dy, dz, ox=0, oy=0, oz=0):
    txt = ""
    if ox != 0 or oy != 0 or oz != 0:
        txt += "translate(["
        txt += str(ox) + ", " + str(oy) + ", " + str(oz)
        txt += "]) "
    txt += "cube(["
    txt += str(dx) + ", " + str(dy) + ", " + str(dz)
    txt += "], center=true);"
    return txt

def makeTagScad(tagdat, psz, bmm, sqmm, dmm,
                part="white", adj=0.01, upsidedown=False):

    tagsz = (psz * sqmm) + (2 * bmm)
    start = ((psz / 2) * sqmm) - (sqmm / 2)

    scad = ""

    # --------------------
    # WHITE = only white pixels
    # --------------------
    if part == "white":
        scad += "union()\n{\n"
        for y in range(psz):
            for x in range(psz):
                if tagdat[y+1][x+1] > 0:  # white pixels
                    if upsidedown:
                        px = start - (x * sqmm)
                    else:
                        px = -start + (x * sqmm)
                    py = start - (y * sqmm)

                    scad += "  " + makeCubeScad(
                        sqmm - adj,
                        sqmm - adj,
                        dmm,
                        px,
                        py,
                        dmm / 2
                    ) + "\n"
        scad += "}\n"

    # --------------------
    # BLACK = base minus white pixels
    # --------------------
    elif part == "black":
        scad += "difference()\n{\n"

        # Full black background
        scad += "  " + makeCubeScad(
            tagsz, tagsz, dmm, 0, 0, dmm / 2
        ) + "\n"

        # Subtract white pixels
        for y in range(psz):
            for x in range(psz):
                if tagdat[y+1][x+1] > 0:
                    if upsidedown:
                        px = start - (x * sqmm)
                    else:
                        px = -start + (x * sqmm)
                    py = start - (y * sqmm)

                    scad += "  " + makeCubeScad(
                        sqmm + adj,
                        sqmm + adj,
                        dmm * 3,
                        px,
                        py,
                        0
                    ) + "\n"

        scad += "}\n"

    return scad


def main():
    ap = argparse.ArgumentParser(description="Make a 3D-printable ArUco tag.")
    ap.add_argument("--tag", type=int, required=True, help="tag number, 0-49")
    ap.add_argument("--size", type=int, default=4, choices=[4, 5, 6, 7],
                    help="squares per side (default 4, what the game reads)")
    ap.add_argument("--square-mm", type=float, default=10, help="width of one square")
    ap.add_argument("--border-mm", type=float, default=10, help="width of the border")
    ap.add_argument("--depth-mm", type=float, default=0.7, help="thickness of the tag")
    ap.add_argument("--out", default=os.path.dirname(os.path.abspath(__file__)),
                    help="folder to write to (default: this one)")
    ap.add_argument("--show", action="store_true", help="preview the tag in a window")
    args = ap.parse_args()
    if not 0 <= args.tag <= 49:
        ap.error("--tag must be between 0 and 49")

    tag = getTagArray(args.tag, args.size)
    for part in ("white", "black"):
        scad = makeTagScad(tag, args.size, args.border_mm, args.square_mm,
                           args.depth_mm, part=part, upsidedown=True)
        name = f"aruco_{args.tag}_{args.size}x{args.size}_{part}.scad"
        path = os.path.join(args.out, name)
        with open(path, "w") as fp:
            fp.write(scad)
        print(f"Wrote {path}")

    if args.show:
        from matplotlib import pyplot as plt
        plt.imshow(tag, cmap="gray")
        plt.axis("off")
        plt.show()


if __name__ == "__main__":
    main()
