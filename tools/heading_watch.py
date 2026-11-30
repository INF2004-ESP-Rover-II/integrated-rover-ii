"""Live heading readout for filming (the dashboard has no heading number).

Shows the same heading the dashboard and the Robo Pico use: the IMU heading
in degrees, clockwise, relative to the last "Set current heading to 0" (or
power-up). Updates in place and also prints a timestamped line when the
heading changes by 1 degree or more, so the log can be pasted as evidence.

Needs: pip install paho-mqtt   (already installed for the dashboard)
Run:   python tools/heading_watch.py
       python tools/heading_watch.py --broker 192.168.50.11 --log heading_m9.txt
Stop:  Ctrl+C. Start the broker first. This only listens, it sends nothing.
"""
import argparse
import json
import sys
import time

import paho.mqtt.client as mqtt


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--broker", default="192.168.50.11")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--log", default=time.strftime("heading_%Y%m%d_%H%M%S.txt"))
    a = ap.parse_args()
    f = open(a.log, "w", encoding="utf-8")
    state = {"last": None, "t0": time.time()}

    def on_message(client, userdata, msg):
        try:
            data = json.loads(msg.payload)
            imu = data["imu"]
            heading = float(imu["heading"]) % 360.0
            status = int(imu.get("status", 0))
            mission = data.get("mission", {}).get("state", "?")
        except (KeyError, TypeError, ValueError):
            return
        ok = "OK" if status == 0 else "IMU FAULT %d" % status
        sys.stdout.write("\r  HEADING %6.1f deg   (%s, mission %s)      " %
                         (heading, ok, mission))
        sys.stdout.flush()
        last = state["last"]
        if last is None or abs(((heading - last + 180) % 360) - 180) >= 1.0:
            f.write("%s  t=%7.2f s  heading %.1f deg  imu %s  mission %s\n" %
                    (time.strftime("%H:%M:%S"), time.time() - state["t0"],
                     heading, ok, mission))
            f.flush()
            state["last"] = heading

    try:
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION1)
    except AttributeError:
        client = mqtt.Client()
    client.on_message = on_message
    client.on_connect = lambda c, u, fl, rc: c.subscribe("robot/telemetry")
    client.connect(a.broker, a.port)
    print("Listening on %s:%d, log file %s. Ctrl+C to stop." %
          (a.broker, a.port, a.log))
    try:
        client.loop_forever()
    except KeyboardInterrupt:
        print("\nstopped")
        f.close()


if __name__ == "__main__":
    main()
