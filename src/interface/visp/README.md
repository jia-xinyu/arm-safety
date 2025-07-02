<div align="center">

# Camera Usage
</div>

## Extrinsic Calibration

Before using visual feedback, you must calibrate the camera to obtain the robot position relative to the camera coordinate. Refer to the [tutorial](https://visp-doc.inria.fr/doxygen/visp-daily/tutorial-calibration-extrinsic.html) for calibration details. Here we briefly summarize as below.

*1)* Acquire robot poses (fMe), images and intrinsics. 
```
cd src/arm-safety/log/data
rosrun arm-safety visp_image --ip 192.168.100.3
```

* Move the chessboard attached to the end-effector to at least **8 to 10** different positions.

* Left-click in the image viewer to acquire data.

* Right-click to end this step.

*2)* Compute camera poses (cMo) from collected images:
```
rosrun arm-safety visp_chess --square_size 0.0262 --input franka_image-%d.png --intrinsic franka_camera.xml --output franka_pose_cPo_%d.yaml
```

*3)* Estimate the transformation (cMf) between the robot base and the camera:
```
rosrun arm-safety visp_calib --data-path . --fPe franka_pose_fPe_%d.yaml --cPo franka_pose_cPo_%d.yaml
```

## AprilTag Detection

Detection test for an [AprilTag](https://visp-doc.inria.fr/doxygen/visp-daily/tutorial-detection-apriltag.html) marker (36h11, 0.12 by 0.12 m square) representing a dynamic obstacle:
```
rosrun arm-safety test_detect
```
