"""Kit-independent frame convention helpers."""

from __future__ import annotations

import torch


def quaternion_xyzw_to_wxyz(quaternion_xyzw: torch.Tensor) -> torch.Tensor:
    """Convert Isaac Lab root quaternion layout to controller WXYZ layout."""

    if not isinstance(quaternion_xyzw, torch.Tensor) or quaternion_xyzw.ndim != 2 or quaternion_xyzw.shape[-1] != 4:
        raise ValueError("quaternion_xyzw must be a Torch tensor with shape [N,4]")
    if not torch.is_floating_point(quaternion_xyzw) or not torch.isfinite(quaternion_xyzw).all():
        raise ValueError("quaternion_xyzw must contain finite floating-point values")
    return torch.cat((quaternion_xyzw[:, 3:4], quaternion_xyzw[:, :3]), dim=-1)
