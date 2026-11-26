# Reference images

Put one photo of each object here, taken with the rover camera from exactly
`KNOWN_DISTANCE` (72 cm by default, set in `JetsonCode.py`):

- `test_tube.jpg`
- `container.jpg`
- `obstacle.jpg`

At startup the detector measures each object's width in pixels in these photos
and uses it to work out the camera's focal length for distance estimates.
