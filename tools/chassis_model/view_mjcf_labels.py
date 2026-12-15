#!/usr/bin/env python3
"""Open the chassis MJCF with selectable MuJoCo name labels.

Keys in the viewer window:
  1  show body names
  2  show joint names
  3  show geom names
  4  show the selected object's name
  0  hide labels

Double-click a part with the left mouse button to select it.
"""

from pathlib import Path
import argparse
import time

import mujoco
import mujoco.viewer


MODEL_PATH = Path(__file__).resolve().parent / "assets/model/mjcf/urdf总装_mujoco.xml"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--azimuth", type=float, default=90.0)
    parser.add_argument("--elevation", type=float, default=-16.0)
    parser.add_argument("--distance", type=float, default=1.6)
    args = parser.parse_args()

    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    label_names = {
        ord("0"): (mujoco.mjtLabel.mjLABEL_NONE, "hidden"),
        ord("1"): (mujoco.mjtLabel.mjLABEL_BODY, "body names"),
        ord("2"): (mujoco.mjtLabel.mjLABEL_JOINT, "joint names"),
        ord("3"): (mujoco.mjtLabel.mjLABEL_GEOM, "geom names"),
        ord("4"): (mujoco.mjtLabel.mjLABEL_SELECTION, "selected object name"),
    }

    label_mode = int(mujoco.mjtLabel.mjLABEL_SELECTION)

    def on_key(key: int) -> None:
        nonlocal label_mode
        setting = label_names.get(key)
        if setting is None:
            return
        label, description = setting
        label_mode = int(label)
        print(f"label mode: {description}", flush=True)

    with mujoco.viewer.launch_passive(
        model, data, key_callback=on_key, show_left_ui=False, show_right_ui=False
    ) as viewer:
        with viewer.lock():
            viewer.cam.azimuth = args.azimuth
            viewer.cam.elevation = args.elevation
            viewer.cam.distance = args.distance
            viewer.cam.lookat[:] = model.stat.center
            viewer.opt.label = label_mode
        viewer.sync()
        print(f"MJCF viewer ready: {MODEL_PATH}", flush=True)
        print("按 1 显示刚体名称，按 2 显示关节名称，按 3 显示 geom 名称，按 4 选中后显示名称，按 0 隐藏标签。", flush=True)
        print("鼠标左键双击零件进行选择。", flush=True)
        last_selected = None
        while viewer.is_running():
            with viewer.lock():
                viewer.opt.label = label_mode
                selected = viewer.perturb.select
                mujoco.mj_forward(model, data)
            if selected != last_selected:
                name = model.body(selected).name.strip() if selected else "(none)"
                viewer.set_texts((
                    mujoco.mjtFontScale.mjFONTSCALE_150,
                    mujoco.mjtGridPos.mjGRID_TOPLEFT,
                    "Selected body\nSelect part\nLabels",
                    f"{name}\nDouble-click left mouse\n1 Body / 2 Joint / 3 Geom / 4 Selected / 0 Off",
                ))
                print(f"selected body: {name}", flush=True)
                last_selected = selected
            viewer.sync()
            time.sleep(1.0 / 60.0)


if __name__ == "__main__":
    main()
