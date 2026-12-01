# ArUco markers

`markers_1-40.pdf` is the printable marker sheet for the rover: IDs 1 to 40 from `DICT_6X6_250`, 6 per A4 page (7 pages). The ESP32-S3 vision firmware reads the same dictionary.

## Printing

1. Print `markers_1-40.pdf` on A4 at **100% / "Actual size"**. Do not use "Fit to page" or "Shrink to fit".
2. Check the 50 mm bar in each page footer with a ruler. If it is not 50 mm, fix the printer scaling and print again.
3. Measure the black square's side on the printed sheet (the PDF draws it at 77 mm).
4. The vision firmware must know that size: set `MARKER_MM` in `firmware/esp32_s3_vision/main/app_main.c` to the measured side and reflash the S3. It is currently `73.0f`, the measured side of the set in use now. A wrong size makes every range off by the same ratio (for example 77 mm prints with `73.0f` read about 5% short).
5. Cut along the square around each marker and keep the white border. The detector needs the white edge around the black square.
6. Print on plain matte paper and keep it flat. Glossy paper glares and a bent marker gives a bad pose (BAD_SHAPE).

## Making other IDs

`make_markers.py` drew the sheet as vectors, so the size is exact. It needs Python with `opencv-python` (for the dictionary).

```
python3 make_markers.py                                         # IDs 1-40, 77 mm -> markers_1-40.pdf
python3 make_markers.py --first 41 --last 60 --mm 77 --out markers_41-60.pdf
```

`--mm` is the black square's side (85 mm at most to fit the cut square). The firmware accepts marker IDs 1 to 249.

## Laying out the map

Node markers are 600 mm apart, centre to centre (`ONBOARD_DRIVE_MARKER_SPACING_MM`). The 470 mm arrival range (`ONBOARD_DRIVE_NODE_ARRIVAL_MM`) was measured on that spacing, so keep it.
