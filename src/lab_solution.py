"""
EE5109 Lab Assignment - Complete Solution
Part I  : QR Code Scanning  → "engine" to Engine area, "gearbox" to Gearbox area
Part II : Colour Detection   → Red→Red area, Blue→Blue area, Green→Green area

Usage:
  python lab_solution.py --mode qr        # Part I only
  python lab_solution.py --mode colour    # Part II only
  python lab_solution.py --mode both      # Both parts
"""

import argparse
import time
import cv2
import numpy as np
import depthai as dai
from pyzbar.pyzbar import decode
from wlkata_controller import WlkataRobotController, PositionMode, Motion

# ─────────────────────────────────────────────
#  CONFIGURATION
# ─────────────────────────────────────────────
COM_PORT  = "COM7"
BAUD_RATE = 115200

# ── Joint angles [J1, J2, J3, J4, J5, J6] ──
# Hover = pick position but J2 raised by 20deg (arm lifted)
INSPECTION_PICK  = [-7,  28, 37, 0, -63, 0]
INSPECTION_HOVER = [-7,   8, 37, 0, -63, 0]  # J2 -20

ENGINE_PICK      = [-63, 42, 14, 0, -63, 0]
ENGINE_HOVER     = [-63, 22, 14, 0, -63, 0]  # J2 -20

GEARBOX_PICK     = [-49, 51,  0, 0, -55, 0]
GEARBOX_HOVER    = [-49, 31,  0, 0, -55, 0]  # J2 -20

RED_PICK         = [35,  57, -10, 5, -40, 15]
RED_HOVER        = [35,  37, -10, 5, -40, 15]  # J2 -20

GREEN_PICK       = [49,  40, 18, 12, -47, 15]
GREEN_HOVER      = [49,  20, 18, 12, -47, 15]  # J2 -20

BLUE_PICK        = [77,  29, 36, 0, -63,  5]
BLUE_HOVER       = [77,   9, 36, 0, -63,  5]  # J2 -20

PUMP_ON_DELAY  = 1.0
PUMP_OFF_DELAY = 0.5

# ── Colour HSV thresholds ──
RED_LOWER1  = np.array([0,   120, 70])
RED_UPPER1  = np.array([10,  255, 255])
RED_LOWER2  = np.array([170, 120, 70])
RED_UPPER2  = np.array([180, 255, 255])
GREEN_LOWER = np.array([56,  60, 30])
GREEN_UPPER = np.array([80, 255, 255])
BLUE_LOWER  = np.array([100, 120, 70])
BLUE_UPPER  = np.array([130, 255, 255])
MIN_PIXELS  = 2000


# ═══════════════════════════════════════════════════════════════════
#  CAMERA
# ═══════════════════════════════════════════════════════════════════
class OakDCamera:
    def __init__(self):
        self.pipeline = None
        self.queue    = None

    def start(self):
        self.pipeline = dai.Pipeline()
        cam     = self.pipeline.create(dai.node.Camera).build()
        cam_out = cam.requestOutput((640, 480), type=dai.ImgFrame.Type.BGR888p)
        self.queue = cam_out.createOutputQueue()
        self.pipeline.start()
        print("OAK-D camera started.")

    def get_frame(self):
        return self.queue.get().getCvFrame()

    def stop(self):
        try:
            if self.pipeline:
                self.pipeline.stop()
        except Exception:
            pass
        cv2.destroyAllWindows()
        print("Camera stopped.")

    def __enter__(self):
        self.start()
        return self

    def __exit__(self, *_):
        self.stop()


# ═══════════════════════════════════════════════════════════════════
#  QR DETECTION
# ═══════════════════════════════════════════════════════════════════
def scan_qr_code(camera, display=True, timeout=15):
    print("Scanning for QR code...")
    deadline = time.time() + timeout
    while time.time() < deadline:
        frame = camera.get_frame()
        codes = decode(frame)
        if display:
            annotated = frame.copy()
            for code in codes:
                pts = np.array(code.polygon, np.int32).reshape((-1, 1, 2))
                cv2.polylines(annotated, [pts], True, (0, 255, 0), 2)
                cv2.putText(annotated, code.data.decode("utf-8"),
                            (code.rect.left, code.rect.top - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
            cv2.imshow("QR Scanner — press Q to skip", annotated)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
        for code in codes:
            text = code.data.decode("utf-8").strip().lower()
            print(f"QR detected: '{text}'")
            cv2.destroyAllWindows()
            return text
    cv2.destroyAllWindows()
    print("No QR code detected.")
    return None


# ═══════════════════════════════════════════════════════════════════
#  COLOUR DETECTION
# ═══════════════════════════════════════════════════════════════════
def detect_colour(camera, display=True, timeout=10):
    print("Detecting colour...")
    deadline = time.time() + timeout
    while time.time() < deadline:
        frame = camera.get_frame()
        hsv   = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        red_mask   = cv2.inRange(hsv, RED_LOWER1, RED_UPPER1) | \
                     cv2.inRange(hsv, RED_LOWER2, RED_UPPER2)
        green_mask = cv2.inRange(hsv, GREEN_LOWER, GREEN_UPPER)
        blue_mask  = cv2.inRange(hsv, BLUE_LOWER,  BLUE_UPPER)

        red_px   = int(cv2.countNonZero(red_mask))
        green_px = int(cv2.countNonZero(green_mask))
        blue_px  = int(cv2.countNonZero(blue_mask))

        detected = None
        label    = "Searching..."
        colour   = (255, 255, 255)

        best = max(red_px, green_px, blue_px)
        if best > MIN_PIXELS:
            if best == red_px:
                detected, label, colour = "red",   f"RED ({red_px}px)",   (0, 0, 255)
            elif best == green_px:
                detected, label, colour = "green", f"GREEN ({green_px}px)", (0, 200, 0)
            else:
                detected, label, colour = "blue",  f"BLUE ({blue_px}px)",  (255, 0, 0)

        if display:
            annotated = frame.copy()
            cv2.putText(annotated, label, (20, 50),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.2, colour, 3)
            cv2.imshow("Colour Detector — press Q to skip", annotated)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

        if detected:
            print(f"Colour detected: {detected.upper()}")
            cv2.destroyAllWindows()
            return detected

    cv2.destroyAllWindows()
    print("No colour detected.")
    return None


# ═══════════════════════════════════════════════════════════════════
#  ROBOT PICK AND PLACE
# ═══════════════════════════════════════════════════════════════════
def pick_from_inspection(robot):
    """Hover over inspection → lower → pump on → lift."""
    print("→ Moving to inspection hover")
    robot.set_joint_angles(INSPECTION_HOVER)
    print("→ Lowering to pick")
    robot.set_joint_angles(INSPECTION_PICK)
    robot.set_pump(True)
    time.sleep(PUMP_ON_DELAY)
    print("→ Lifting")
    robot.set_joint_angles(INSPECTION_HOVER)

def place_at(robot, hover, pick):
    """Move to area hover → lower → pump off → lift."""
    print("→ Moving to drop zone hover")
    robot.set_joint_angles(hover)
    print("→ Lowering to drop")
    robot.set_joint_angles(pick)
    robot.set_pump(False)
    time.sleep(PUMP_OFF_DELAY)
    print("→ Lifting away")
    robot.set_joint_angles(hover)

def return_home(robot):
    print("→ Returning to zero")
    robot.set_joint_angles([0, 0, 0, 0, 0, 0])


# ═══════════════════════════════════════════════════════════════════
#  PART I — QR SORTING
# ═══════════════════════════════════════════════════════════════════
def run_qr_sorting(robot, camera, n_objects=4):
    print("\n" + "="*50)
    print("  PART I — QR CODE SORTING")
    print("="*50)

    for i in range(1, n_objects + 1):
        print(f"\n--- Object {i} of {n_objects} ---")
        input("Place object in inspection area then press ENTER...")

        # Scan
        robot.set_joint_angles(INSPECTION_HOVER)
        qr_data = scan_qr_code(camera)

        if qr_data is None:
            print("⚠ No QR detected — skipping.")
            continue

        if "gearbox" in qr_data:
            dest_hover, dest_pick, label = GEARBOX_HOVER, GEARBOX_PICK, "GEARBOX"
        elif "engine" in qr_data:
            dest_hover, dest_pick, label = ENGINE_HOVER, ENGINE_PICK, "ENGINE"
        else:
            print(f"⚠ Unknown QR '{qr_data}' — skipping.")
            continue

        print(f"✔ '{qr_data}' → {label} area")
        pick_from_inspection(robot)
        place_at(robot, dest_hover, dest_pick)
        return_home(robot)

    print("\nPart I complete.")


# ═══════════════════════════════════════════════════════════════════
#  PART II — COLOUR SORTING
# ═══════════════════════════════════════════════════════════════════
def run_colour_sorting(robot, camera, n_objects=4):
    print("\n" + "="*50)
    print("  PART II — COLOUR SORTING")
    print("="*50)

    for i in range(1, n_objects + 1):
        print(f"\n--- Object {i} of {n_objects} ---")
        input("Place object in inspection area then press ENTER...")

        robot.set_joint_angles(INSPECTION_HOVER)
        colour = detect_colour(camera)

        if colour is None:
            print("⚠ No colour detected — skipping.")
            continue

        if colour == "red":
            dest_hover, dest_pick, label = RED_HOVER,   RED_PICK,   "RED"
        elif colour == "green":
            dest_hover, dest_pick, label = GREEN_HOVER, GREEN_PICK, "GREEN"
        elif colour == "blue":
            dest_hover, dest_pick, label = BLUE_HOVER,  BLUE_PICK,  "BLUE"
        else:
            print(f"⚠ Unknown colour '{colour}' — skipping.")
            continue

        print(f"✔ {label} object → {label} area")
        pick_from_inspection(robot)
        place_at(robot, dest_hover, dest_pick)
        return_home(robot)

    print("\nPart II complete.")


# ═══════════════════════════════════════════════════════════════════
#  ENTRY POINT
# ═══════════════════════════════════════════════════════════════════
def main():
    parser = argparse.ArgumentParser(description="EE5109 Lab Solution")
    parser.add_argument("--mode",    choices=["qr", "colour", "both"], default="both")
    parser.add_argument("--port",    default=COM_PORT)
    parser.add_argument("--objects", type=int, default=4)
    args = parser.parse_args()

    robot  = WlkataRobotController(port=args.port, baudrate=BAUD_RATE, timeout=1)
    camera = OakDCamera()

    try:
        camera.start()
        print("Homing robot arm...")
        robot.home()  # home once at start only

        if args.mode in ("qr", "both"):
            run_qr_sorting(robot, camera, n_objects=args.objects)

        if args.mode in ("colour", "both"):
            run_colour_sorting(robot, camera, n_objects=args.objects)

    finally:
        camera.stop()
        robot.disconnect()
        print("\nAll done. Robot disconnected.")


if __name__ == "__main__":
    main()
