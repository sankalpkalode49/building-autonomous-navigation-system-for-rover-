# Autonomous Navigation System for a Rover

In 2024 our team took part in a rover-building competition. The task was to build an autonomous rover that finds a test tube, picks it up and carries it to a container, while avoiding obstacles and craters on the way.

This repository has the navigation code that ran on the rover.

▶️ [Watch the rover in action (demo.mp4)](demo.mp4)

## What the rover does

1. Spins until the camera sees the test tube.
2. Turns to keep the tube in the middle of the frame and drives towards it.
3. Slows down and prepares the arm when it is close, then stops and picks the tube up.
4. Searches for the container the same way, drives to it and drops the tube.

Obstacle and crater avoidance is available with `--avoid-obstacles`, but it is experimental and was not used in the competition run.

## Hardware

- **Compute:** NVIDIA Jetson Nano 4 GB, chosen for real-time object detection on board.
- **Camera:** USB camera.
- **Motors:** a microcontroller that receives single-character commands over serial (9600 baud) and drives the wheels and arm.

| Command | Action |
|---|---|
| `f` / `b` | forward / backward |
| `l` / `r` | turn left / right |
| `s` | stop |
| `m` | prepare the arm for pickup |
| `p`, `n`, `j` | pick-up sequence |
| `z` | drop the test tube |
| `v` | extra arm command (manual mode) |

## Object detection

We used **YOLOv5s**: it gave the best balance of accuracy and speed on the Jetson Nano, and larger models were too slow.

No existing dataset fitted the task, so we built and labelled our own with [Roboflow](https://roboflow.com/). The classes are `test_tube`, `container`, `obstacle` and `crater`. The model was trained with the official [YOLOv5 repository](https://github.com/ultralytics/yolov5).

The PyTorch `.pt` model was too heavy for the Jetson Nano, so we converted it to a TensorRT engine with [tensorrtx](https://github.com/wang-xinyu/tensorrtx). TensorRT also made inference much faster.

Distance to each object is estimated from a single camera. A reference photo taken at a known distance (72 cm) gives the focal length in pixels. After that, `distance = real_width × focal_length / width_in_pixels`.

## Files

| File | Purpose |
|---|---|
| `JetsonCode.py` | Main loop: detection, distance estimate, navigation and manual control |
| `YOLO_inference.py` | TensorRT YOLOv5 wrapper: pre-processing, inference, NMS |
| `reference_images/` | Reference photos used to work out the focal length |
| `demo.mp4` | Video of the rover |

## Running it

On the Jetson, with JetPack installed:

```bash
pip3 install -r requirements.txt
```

Build the TensorRT engine and plugin library with tensorrtx, and put them in `yolov5/build/`. Add the reference photos to `reference_images/`. Then run:

```bash
python3 JetsonCode.py --port /dev/ttyUSB0
```

Useful options: `--engine`, `--plugin`, `--camera`, `--conf`, `--ref-dir`, `--avoid-obstacles`, `--start-autonomous`.

The rover starts in **manual mode**. In the camera window:

- `m` switches between manual and autonomous mode.
- `q` quits.
- In manual mode, `w` `a` `s` `d` drive and `t` stops.
