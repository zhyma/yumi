# External source dependencies

`yumi_core.repos` is intentionally empty: the non-EGM 20-slot and gripper protocol is implemented and tested by the in-repository `yumi_rapid_protocol` package, so core control does not require ROS 1 `simple_message`, `abb_driver`, `abb_rws_interface`, or any EGM library.

Camera and simulation source manifests will only be added after P8/P9 choose and verify concrete upstream repositories and exact commit SHAs. Placeholder URLs or branch-only revisions are deliberately not recorded.
