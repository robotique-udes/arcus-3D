# arcus-3D

Code shared by the real Arcus 3D car (`arcus-onboard`) and the simulation (`arcus-simulation`).

| Package | What it does |
| --- | --- |
| `arcus_description` | Robot model of the car: URDF + meshes, ZED X mount, IMU frame. `launch/description.launch.py` runs `robot_state_publisher`; the car and the sim both include it so their TF trees match. `urdf/car.urdf` and `meshes/car/` are generated from the sim's MuJoCo car: after a change there, run `arcus_description/scripts/regenerate_car_urdf.sh`. |
| `arcus_localization` | EKF (`odom -> base_link`, `/odometry/filtered`) and RTAB-Map on the ZED (`map -> odom`). `launch/localization.launch.py`; config in `config/ekf.yaml` and `config/rtabmap.yaml`. |
| `arcus_master` | Chooses which `/drive` source reaches the car (priority, deadman, heartbeat). |
| `drive_controller` | Joystick driving (`/controller/drive`, deadman). |
| `pure_pursuit` | Waypoint following (`/pure_pursuit/drive`). |
| `arcus_msgs` | Messages and services. |
