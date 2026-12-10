# Packaged CAD/MJCF assets

`model/` is a self-contained copy of the chassis model input used by
`tools/chassis_model/sim_balance.py`. It contains the MJCF, every STL mesh named
by that MJCF, the source URDF/assembly table, and the model conversion script.
The assets were copied from `/home/yeht/ZZU_LEG_CODE/model` when the training
bundle was prepared. The active simulator now resolves the local copy first;
`ZZU_MODEL_ROOT` can override it for an external model tree.

The RL environment uses the planarized/contact-adjusted scene generated from
the MJCF in `sim_balance.py`: 0.1 ms physics substeps and a 1 ms control tick.
The raw CAD MJCF has its original zero-gravity, 2 ms configuration; it is an
input model, not the final RL scene by itself.
