"""Autonomous navigation for the test-tube rover (runs on the Jetson Nano).

The rover looks for the test tube, drives to it and picks it up, then looks
for the container, drives to it and drops the tube. Commands are sent to the
motor controller as single characters over serial.

Keys in the camera window:
    m       switch between manual and autonomous mode
    q       quit
    manual mode: w/a/s/d drive, t stop, p/z/v arm commands
"""
import argparse
import os
import time

import cv2
import serial

from YOLO_inference import YoloTRT

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))

# Class names, in the same order as the `names:` list in the data.yaml the
# engine was trained with.
CLASSES = ["test_tube", "container", "obstacle", "crater"]

# Real object widths in cm, used for the single-camera distance estimate.
TT_WIDTH = 8
CONTAINER_WIDTH = 15
OBSTACLE_WIDTH = 15
CRATER_WIDTH = 20
# Distance (cm) at which the reference images were taken.
KNOWN_DISTANCE = 72

# Empirical correction factors tuned on the competition arena.
CONTAINER_DISTANCE_SCALE = 254
OBSTACLE_DISTANCE_SCALE = 2

# Stopping distances (cm).
TT_SLOW_DOWN_DISTANCE = 34   # send 'm' (prepare arm) once inside this range
TT_PICK_DISTANCE = 13        # stop and pick up the tube
CONTAINER_DROP_DISTANCE = 23 # stop and drop the tube
OBSTACLE_AVOID_DISTANCE = 40 # only used with --avoid-obstacles

# Mission stages.
FIND_TUBE, FIND_CONTAINER, DONE = 0, 1, 2


def parse_args():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", default="/dev/ttyUSB0", help="motor controller serial port")
    p.add_argument("--baud", type=int, default=9600)
    p.add_argument("--camera", type=int, default=0, help="camera index for cv2.VideoCapture")
    p.add_argument("--engine", default="yolov5/build/final_vr.engine", help="TensorRT engine file")
    p.add_argument("--plugin", default="yolov5/build/libmyplugins.so", help="TensorRT plugin library")
    p.add_argument("--conf", type=float, default=0.45, help="detection confidence threshold")
    p.add_argument("--ref-dir", default=os.path.join(SCRIPT_DIR, "reference_images"),
                   help="folder with test_tube.jpg, container.jpg and obstacle.jpg taken at KNOWN_DISTANCE")
    p.add_argument("--avoid-obstacles", action="store_true",
                   help="turn around obstacles and craters (experimental, not used in the competition run)")
    p.add_argument("--start-autonomous", action="store_true", help="start in autonomous instead of manual mode")
    return p.parse_args()


class Rover:
    """Serial link to the motor controller.

    Repeated movement commands are only sent when they change, so the 9600 baud
    link is not flooded with the same byte on every frame.
    """

    def __init__(self, port, baud):
        self.ser = serial.Serial(port, baud)
        self.last = None

    def move(self, cmd):
        if cmd != self.last:
            self.ser.write(cmd)
            self.last = cmd

    def action(self, *cmds):
        """One-shot commands (arm moves etc.) that must always be sent."""
        for cmd in cmds:
            self.ser.write(cmd)
        self.last = cmds[-1]


def object_detector(model, image):
    """Return [class_name, box_width_px, (center_x, center_y)] for each detection we care about."""
    data_list = []
    results, _ = model.Inference(image)
    for detection in results:
        class_id = detection["class"]
        x1, y1, x2, y2 = detection["box"][:4]
        center = (int((x1 + x2) / 2), int((y1 + y2) / 2))
        width = abs(int(x2 - x1))
        if class_id in CLASSES and width > 0:
            data_list.append([class_id, width, center])
    return data_list


def focal_length_finder(measured_distance, real_width, width_in_rf):
    return (width_in_rf * measured_distance) / real_width


def distance_finder(focal_length, real_object_width, width_in_frame):
    return (real_object_width * focal_length) / width_in_frame


def reference_focal_length(model, ref_dir, filename, class_name, real_width):
    path = os.path.join(ref_dir, filename)
    image = cv2.imread(path)
    if image is None:
        raise FileNotFoundError(f"Reference image not found: {path}")
    widths = [w for cls, w, _ in object_detector(model, image) if cls == class_name]
    if not widths:
        raise RuntimeError(f"No {class_name} detected in reference image {path}")
    return focal_length_finder(KNOWN_DISTANCE, real_width, widths[0])


def avoid(rover, obstacle_x, frame_width):
    """Drive around an obstacle: step sideways away from it, go past, turn back."""
    away, back = (b"r", b"l") if obstacle_x < frame_width / 2 else (b"l", b"r")
    rover.action(away)
    time.sleep(1)
    rover.action(b"f")
    time.sleep(2)
    rover.action(back)


def main():
    args = parse_args()
    rover = Rover(args.port, args.baud)
    model = YoloTRT(library=args.plugin, engine=args.engine, conf=args.conf,
                    yolo_ver="v5", categories=CLASSES)

    focal_tt = reference_focal_length(model, args.ref_dir, "test_tube.jpg", "test_tube", TT_WIDTH)
    focal_container = reference_focal_length(model, args.ref_dir, "container.jpg", "container", CONTAINER_WIDTH)
    focal_obstacle = reference_focal_length(model, args.ref_dir, "obstacle.jpg", "obstacle", OBSTACLE_WIDTH)

    cap = cv2.VideoCapture(args.camera)
    if not cap.isOpened():
        raise RuntimeError(f"Could not open camera {args.camera}")

    manual_mode = not args.start_autonomous
    stage = FIND_TUBE
    arm_prepared = False

    while True:
        ret, frame = cap.read()
        if not ret:
            break
        frame_width = frame.shape[1]
        left_edge, right_edge = frame_width / 3, 2 * frame_width / 3

        tube = container = obstacle = None  # (x, distance_cm) of the detection, if seen
        for class_id, width, (x, y) in object_detector(model, frame):
            if class_id == "test_tube":
                dist = distance_finder(focal_tt, TT_WIDTH, width)
                tube = (x, dist)
            elif class_id == "container":
                dist = distance_finder(focal_container, CONTAINER_WIDTH, width) * CONTAINER_DISTANCE_SCALE
                container = (x, dist)
            elif class_id in ("obstacle", "crater"):
                real_width = OBSTACLE_WIDTH if class_id == "obstacle" else CRATER_WIDTH
                dist = distance_finder(focal_obstacle, real_width, width) * OBSTACLE_DISTANCE_SCALE
                if obstacle is None or dist < obstacle[1]:
                    obstacle = (x, dist)
            else:
                continue
            cv2.circle(frame, (x, y), width // 2, (255, 255, 255))
            cv2.putText(frame, f"Dis: {round(dist, 2)} cm", (x + 5, y + 13),
                        cv2.FONT_HERSHEY_COMPLEX, 0.48, (0, 255, 255), 2)

        if not manual_mode:
            target = tube if stage == FIND_TUBE else container if stage == FIND_CONTAINER else None

            if stage == DONE:
                rover.move(b"s")
            elif args.avoid_obstacles and obstacle and obstacle[1] < OBSTACLE_AVOID_DISTANCE \
                    and left_edge <= obstacle[0] <= right_edge:
                avoid(rover, obstacle[0], frame_width)
            elif target is None:
                rover.move(b"r")  # spin to search
            elif target[0] < left_edge:
                rover.move(b"l")
            elif target[0] > right_edge:
                rover.move(b"r")
            elif stage == FIND_TUBE:
                dist = round(target[1])
                if dist <= TT_PICK_DISTANCE:
                    rover.action(b"s", b"p", b"n", b"j")  # stop and pick up the tube
                    stage = FIND_CONTAINER
                    print("Test tube picked up, looking for the container")
                else:
                    if dist <= TT_SLOW_DOWN_DISTANCE and not arm_prepared:
                        rover.action(b"m")
                        arm_prepared = True
                    rover.move(b"f")
            else:  # FIND_CONTAINER, container centred
                if round(target[1]) <= CONTAINER_DROP_DISTANCE:
                    rover.action(b"s", b"z")  # stop and drop the tube
                    stage = DONE
                    print("Test tube dropped, mission complete")
                else:
                    rover.move(b"f")

        cv2.imshow("frame", frame)

        key = cv2.waitKey(1)
        if key == ord("q"):
            break
        elif key == ord("m"):
            manual_mode = not manual_mode
            rover.action(b"s")
            print("Switched to", "manual" if manual_mode else "autonomous", "mode")
        elif manual_mode:
            manual_keys = {"w": b"f", "a": b"l", "d": b"r", "s": b"b", "t": b"s",
                           "p": b"p", "z": b"z", "v": b"v"}
            if key != -1 and chr(key & 0xFF) in manual_keys:
                rover.action(manual_keys[chr(key & 0xFF)])

    rover.action(b"s")
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
