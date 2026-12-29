# NAS Data Sync Cutter

Python desktop tool for scanning excavator datasets, synchronizing five data streams, cutting synchronized segments, and exporting HDF5 files.

## Run

```bash
pip install -r requirements.txt
python -m data_tool_app
```

On Windows, build an executable with:

```bat
build_windows.bat
```

## Expected Input Layout

```text
dataset_root/
  bag/<episode_id>.json
  camera_data/<episode_id>_camera_0/*.jpg
  camera_data/<episode_id>_camera_1/*.jpg
  grayPicture/<episode_id>_graypic/*.png
  rangePicture/<episode_id>_rangepic/*.png
```

For a dataset root named `20260518_sy200data`, the tool writes synchronized data under a sibling output folder named `20260518_sy200data_outputs/`:

```text
20260518_sy200data_outputs/
  processed/
  slices/
  hdf5_dataset/
```

Original input files are never modified, and generated files are not mixed into the raw dataset folder.

## Large JSON Auto Split

During scan, any episode whose JSON has more than 5000 frames is split automatically before it is shown in the app. Split outputs are written under:

```text
20260518_sy200data_outputs/
  split/<source_episode>/<start_ms>_<end_ms>/
```

Each split folder keeps the same `bag/`, `camera_data/`, `grayPicture/`, and `rangePicture/` layout, so the smaller timestamp chunks can be synchronized, sliced, and exported normally. The original dataset is not modified.
