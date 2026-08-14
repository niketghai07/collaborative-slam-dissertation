# Collaborative SLAM with Two TurtleBot 4 Lite Robots

Scripts written for an MSc dissertation at Trinity College Dublin, 2026.

| Script | Purpose |
|---|---|
| `robot_publisher.py` | Publishes a numbered message, used to test the link between robots |
| `robot_subscriber.py` | Receives and logs those messages |
| `odom_share.py` | Shares each robot's position with the other |
| `map_merge.py` | Merges two saved occupancy grids and compares maps |

## Requirements

ROS 2 Humble for the first three scripts. `map_merge.py` needs Python 3 with
numpy, pillow and pyyaml, and runs offline on saved maps.

## Usage

```bash
python3 odom_share.py robot1 robot2

python3 map_merge.py merge mapA mapB --dx 2.30 --dy -2.02 --dyaw 82
python3 map_merge.py search mapA mapB
python3 map_merge.py compare merged groundtruth --align
```
