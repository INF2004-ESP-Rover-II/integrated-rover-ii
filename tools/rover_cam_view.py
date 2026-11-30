#!/usr/bin/env python3
"""Rover camera viewer: polls the ESP32 /capture endpoint, shows the frame and
draws every ArUco marker OpenCV finds (DICT_6X6_250), with its pixel width and
height. A floor marker looks short and wide; the height tells you how readable
it is. Use with the rover STOPPED; close it before DFS (it adds load on the ESP32).

    venv/bin/python -m pip install opencv-python numpy      # first time only
    venv/bin/python tools/rover_cam_view.py                 # window, q to quit, s = snapshot
    venv/bin/python tools/rover_cam_view.py --headless      # text only (no window)
"""
import argparse
import time
import urllib.request

import cv2
import numpy as np

# Standard Huffman tables. UVC webcams leave them out of MJPEG frames
# (same table as firmware/esp32_s3_vision/main/mjpeg_dht.c).
STD_DHT = bytes.fromhex(
    "ffc4001f0000010501010101010100000000000000000102030405060708090a0bffc400b51000020103030204030505"
    "04040000017d01020300041105122131410613516107227114328191a1082342b1c11552d1f02433627282090a161718"
    "191a25262728292a3435363738393a434445464748494a535455565758595a636465666768696a737475767778797a83"
    "8485868788898a92939495969798999aa2a3a4a5a6a7a8a9aab2b3b4b5b6b7b8b9bac2c3c4c5c6c7c8c9cad2d3d4d5d6"
    "d7d8d9dae1e2e3e4e5e6e7e8e9eaf1f2f3f4f5f6f7f8f9faffc4001f0100030101010101010101010000000000000102"
    "030405060708090a0bffc400b51100020102040403040705040400010277000102031104052131061241510761711322"
    "328108144291a1b1c109233352f0156272d10a162434e125f11718191a262728292a35363738393a434445464748494a"
    "535455565758595a636465666768696a737475767778797a82838485868788898a92939495969798999aa2a3a4a5a6a7"
    "a8a9aab2b3b4b5b6b7b8b9bac2c3c4c5c6c7c8c9cad2d3d4d5d6d7d8d9dae2e3e4e5e6e7e8e9eaf2f3f4f5f6f7f8f9fa"
)


def add_dht(jpeg):
    """Insert the standard DHT before the first SOS marker if the frame has none."""
    sos = jpeg.find(b"\xff\xda")
    if sos < 0 or jpeg.find(b"\xff\xc4", 0, sos) >= 0:
        return jpeg
    return jpeg[:sos] + STD_DHT + jpeg[sos:]


def grab(url, timeout):
    with urllib.request.urlopen(url, timeout=timeout) as reply:
        data = reply.read()
    frame = cv2.imdecode(np.frombuffer(add_dht(data), np.uint8), cv2.IMREAD_COLOR)
    if frame is None:
        raise ValueError("could not decode %d bytes" % len(data))
    return frame


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--url", default="http://192.168.50.5/capture")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--period", type=float, default=0.3, help="seconds between grabs")
    args = parser.parse_args()

    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_250))
    last_ok = time.time()
    while True:
        try:
            frame = grab(args.url, 2.0)
        except Exception as error:  # network or decode problem: keep trying
            print("no frame:", error)
            time.sleep(1.0)
            continue
        height, width = frame.shape[:2]
        corners, ids, rejected = detector.detectMarkers(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        summary = []
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            for quad, marker in zip(corners, ids.flatten()):
                pts = quad.reshape(4, 2)
                w = float(np.ptp(pts[:, 0]))
                h = float(np.ptp(pts[:, 1]))
                summary.append("%d (%.0fx%.0f px, bottom y=%.0f)" % (marker, w, h, pts[:, 1].max()))
        # Candidates the detector found but could not decode (too squashed/blurred).
        if rejected is not None and len(rejected):
            cv2.aruco.drawDetectedMarkers(frame, rejected, borderColor=(0, 0, 255))
        now = time.time()
        rate = 1.0 / max(now - last_ok, 1e-3)
        last_ok = now
        text = "visible: " + (", ".join(summary) if summary else "none") + \
               "   | rejected candidates: %d | %.1f fps" % (0 if rejected is None else len(rejected), rate)
        print(text)
        if args.headless:
            time.sleep(args.period)
            continue
        cv2.putText(frame, "visible: " + (", ".join(str(s.split()[0]) for s in summary) or "none"),
                    (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        cv2.line(frame, (0, height - 4), (width, height - 4), (0, 165, 255), 1)
        cv2.imshow("rover camera (q quit, s snapshot)", frame)
        key = cv2.waitKey(max(1, int(args.period * 1000))) & 0xFF
        if key == ord("q"):
            break
        if key == ord("s"):
            name = "cam_%s.png" % time.strftime("%H%M%S")
            cv2.imwrite(name, frame)
            print("saved", name)
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
