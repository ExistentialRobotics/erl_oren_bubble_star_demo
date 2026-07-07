#!/usr/bin/env python3
"""Wrapper around oren_ros mapping_node for the depth-via-ROS path.

OREN's DataConfig injects `depth_storage_dtype` into dataset_args, which
RosDataLoader.__init__ rejects; rather than patch vendored external/oren, we
monkeypatch it to drop unaccepted kwargs, then defer to OREN's entry point.
"""

import inspect

import oren_ros.ros_dataloader as _rdl

_orig_init = _rdl.RosDataLoader.__init__
_accepted = set(inspect.signature(_orig_init).parameters)


def _tolerant_init(self, ros_node, **kwargs):
    dropped = [k for k in kwargs if k not in _accepted]
    if dropped:
        ros_node.get_logger().info(
            f"[oren_mapping_node] ignoring dataset_args not used by "
            f"RosDataLoader: {dropped}")
    _orig_init(self, ros_node, **{k: v for k, v in kwargs.items() if k in _accepted})


_rdl.RosDataLoader.__init__ = _tolerant_init

from oren_ros.node.mapping_node import main  # noqa: E402  (after the patch)

if __name__ == "__main__":
    # Swallow the shutdown SIGINT (re-raised by OREN after its own cleanup) so the
    # node exits 0 instead of dumping a traceback.
    try:
        main()
    except KeyboardInterrupt:
        pass
