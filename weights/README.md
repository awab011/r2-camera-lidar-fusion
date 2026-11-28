# Model weights

Weights are not committed to this repo (too large, and they change often).

| File | Used by | Purpose |
|---|---|---|
| `main.engine` / `main.pt` | `kfs_camera_node` (`main_model`) | YOLO detector: `BLUE_KFS`, `RED_KFS` |
| `authenticity.engine` | `kfs_camera_node` (`auth_model`) | Classifier: Fake / R1 / R2 KFS |
| `osnet_x1_0_msmt17.pt` | `kfs_camera_node` (`reid_weights`) | Re-ID weights, only for `tracker_type:=strongsort` |

**TODO:** add the download link (e.g. the HuggingFace model repo) and the exact
file names, then pass the paths as ROS parameters:

```bash
ros2 run r2 kfs_camera_node --ros-args \
  -p main_model:=$PWD/weights/main.engine \
  -p auth_model:=$PWD/weights/authenticity.engine
```

TensorRT `.engine` files are GPU-specific. Rebuild them on the target machine from
the `.pt` with `src/r2/r2/helpers/pt_to_engine.py`.
