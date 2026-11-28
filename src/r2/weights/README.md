# Model weights

Put the model files here before building (they are git-ignored):

| File | Parameter | What it is |
|---|---|---|
| `main.engine` (or `.pt`) | `main_model` | YOLO detector, classes `BLUE_KFS`, `RED_KFS` |
| `authenticity.engine` (or `.pt`) | `auth_model` | Classifier: Fake / R1 / R2 KFS |
| `osnet_x1_0_msmt17.pt` | `reid_weights` | Re-ID weights, only for `tracker_type:=strongsort` |

`colcon build` installs this folder to `share/r2/weights`, which is where the nodes
look by default. You can also point to another folder with
`export R2_WEIGHTS_DIR=/path/to/weights` or the `weights_dir` launch argument.

TensorRT `.engine` files only work on the GPU they were built on. Rebuild them from
the `.pt` with:

```bash
python3 r2/helpers/pt_to_engine.py --weights main.pt --half
```
