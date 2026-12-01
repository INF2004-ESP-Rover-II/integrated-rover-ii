#!/usr/bin/env python3
"""
Printable ArUco markers on A4, 6 per page, drawn as vectors so the size is exact.

Usage:
    python3 make_markers.py                          # IDs 1-40, 77 mm, markers_1-40.pdf
    python3 make_markers.py --first 1 --last 40 --mm 77 --out markers_1-40.pdf

Print at 100% / "Actual size" (not "Fit to page"), then check the 50 mm bar
in the footer with a ruler. --mm is the black square's side, the number to
pass as --marker-mm to the pose scripts.
"""

import argparse

import cv2

PT = 72 / 25.4                 # points per mm
PAGE_W, PAGE_H = 210, 297      # A4, mm
BOX = 91                       # cut square around each marker, mm
COL_X = (52.5, 157.5)          # box centres, mm from the left
ROW_Y = (52.5, 145.5, 238.5)   # box centres, mm from the top


def marker_ops(bits, x0, y0, size):
    """PDF fill ops for one marker; (x0, y0) is its top-left corner in mm from the page top-left."""
    n = len(bits)
    m = size / n
    ops = []
    for r, row in enumerate(bits):
        c = 0
        while c < n:
            if row[c]:
                c += 1
                continue
            start = c
            while c < n and not row[c]:
                c += 1
            x, y = x0 + start * m, PAGE_H - (y0 + (r + 1) * m)  # PDF y goes up
            ops.append(f"{x*PT:.3f} {y*PT:.3f} {(c-start)*m*PT:.3f} {m*PT:.3f} re")
    return "0 g\n" + "\n".join(ops) + "\nf\n"


def text(x, y, size, s, grey=0.4):
    return f"BT /F1 {size} Tf {grey} g {x*PT:.2f} {(PAGE_H-y)*PT:.2f} Td ({s}) Tj ET\n"


def page_stream(ids, dictionary, mm, dict_name):
    s = ""
    for i, mid in enumerate(ids):
        cx, cy = COL_X[i % 2], ROW_Y[i // 2]
        s += (f"0.75 G 0.3 w [2 2] 0 d {(cx-BOX/2)*PT:.2f} {(PAGE_H-cy-BOX/2)*PT:.2f} "
              f"{BOX*PT:.2f} {BOX*PT:.2f} re S [] 0 d\n")
        bits = cv2.aruco.generateImageMarker(dictionary, mid, 8) // 255  # 1 px per module
        s += marker_ops(bits, cx - mm / 2, cy - mm / 2, mm)
        s += text(cx - BOX / 2 + 2, cy + BOX / 2 - 2, 8, f"ID {mid}")
    # footer: settings plus a 50 mm bar to check the print scale
    s += f"0 g {10*PT:.2f} {8*PT:.2f} {50*PT:.2f} {1*PT:.2f} re f\n"
    s += text(64, PAGE_H - 8, 8, f"<- must measure 50 mm (print at 100% / Actual size)  -  "
                                  f"{dict_name}, {mm:g} mm black square", 0.3)
    return s


def write_pdf(path, streams):
    objs = ["<< /Type /Catalog /Pages 2 0 R >>", None,
            "<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>"]
    kids = []
    for s in streams:
        objs.append(f"<< /Length {len(s)} >>\nstream\n{s}endstream")
        objs.append(f"<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {PAGE_W*PT:.2f} {PAGE_H*PT:.2f}] "
                    f"/Resources << /Font << /F1 3 0 R >> >> /Contents {len(objs)} 0 R >>")
        kids.append(f"{len(objs)} 0 R")
    objs[1] = f"<< /Type /Pages /Kids [{' '.join(kids)}] /Count {len(kids)} >>"
    out, offsets = "%PDF-1.4\n", []
    for i, o in enumerate(objs, 1):
        offsets.append(len(out))
        out += f"{i} 0 obj\n{o}\nendobj\n"
    xref = len(out)
    out += f"xref\n0 {len(objs)+1}\n0000000000 65535 f \n"
    out += "".join(f"{o:010d} 00000 n \n" for o in offsets)
    out += f"trailer\n<< /Size {len(objs)+1} /Root 1 0 R >>\nstartxref\n{xref}\n%%EOF\n"
    with open(path, "w", encoding="latin-1") as f:
        f.write(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--first", type=int, default=1)
    ap.add_argument("--last", type=int, default=40)
    ap.add_argument("--mm", type=float, default=77, help="black square side, mm (max ~85)")
    ap.add_argument("--dict", default="DICT_6X6_250")
    ap.add_argument("--out")
    args = ap.parse_args()

    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, args.dict))
    ids = list(range(args.first, args.last + 1))
    streams = [page_stream(ids[i:i + 6], dictionary, args.mm, args.dict) for i in range(0, len(ids), 6)]
    out = args.out or f"markers_{args.first}-{args.last}.pdf"
    write_pdf(out, streams)
    print(f"{out}: {len(ids)} markers on {len(streams)} pages, {args.mm:g} mm, {args.dict}")


if __name__ == "__main__":
    main()
