# AGX backend source and boundary

- Snapshot: `/home/shvei/agx-retargeting`, commit `23b04ef5f38def35ab9911c9b77b468f0a1e25c9`, clean worktree at copy time. `VENDOR_MANIFEST.json` records every snapshotted file hash.
- The algorithm's Python `core/`, `opt/`, `types.py`, `adapter.py`, root/config initializers, Revo2/optimizer profiles and both Revo2 URDFs are copied unchanged into a private namespace. They do not depend on the original checkout at runtime.
- Upstream core license: MIT, copyright 2026 siyiovo. Revo2 model license: MIT, copyright 2026 aalicecc. Both original license texts are bundled. The upstream algorithm document is bundled as `AGX_ALGORITHM.md`.
- Meshes, Viser, WebXR, UDE Glove networking and AGX's hardware output are intentionally not copied. Pinocchio FK does not require the URDF's mesh files; this package does not load their visual geometry.
- Added integration: named/confidence-checked Wuji skeletons, relative source time, name-based independent-joint reordering and normalized travel mapping into the existing ROS angle contract, freshness/failure watchdogs and diagnostics.
- The existing retargeter, bridge, speed PD, motor enable/fault gate and original backend's `demo.yaml` remain unchanged. AGX now defaults to its independent `config/revo2_control.yaml` for travel/control and `config/agx.yaml` for algorithm options. Initial control values are preserved at the split; there is no automatic gain/travel change. The AGX node never imports pyAgxArm or opens CAN. The existing bridge owns actual hardware output.
- `thumb_mode`, legacy thumb calibration and four-finger angle corrections do not configure this backend. AGX reads skeleton geometry, not joint angle messages. AGX-specific parameters are startup-only.
- Upstream's bounded best iterate is accepted on iteration-budget exhaustion unless `agx_require_convergence=true`; non-finite/out-of-range results and expired frames are always rejected. This is not force control, collision avoidance or a contact guarantee.
- Dependencies are installed in a separate Python 3.10 environment. No global ROS/Python packages are upgraded by the setup script.
