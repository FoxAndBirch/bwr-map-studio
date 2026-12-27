"""Engine-agnostic 2-part deep drop-lip clearance guard (pure math + numpy).

Shared by MW3 (tools/mapstudio/layer1_bake.py) and WaW (tools/navbake/t4_moves.py)
with zero game-specific host imports.

For deep drops (|dz| > 36 u):
  (a) Vertical standing hull (+-15 x 70 u) at landing from take_z + 0.5 down to land_z + 2.0:
      passes immediately if take_z - hit_z >= 18.0 u (and neither startsolid nor allsolid).
  (b) When the vertical shaft hits a lip (< 18.0 u clearance), require a 24.0 u horizontal
      push past takeoff along drop yaw at take_z + 0.5 to clear solid walls (frac >= 0.99
      and neither startsolid nor allsolid).
"""
from __future__ import annotations

import numpy as np

DROP_LIP_MIN_DZ_U = 36.0        # only check drop-lip snag on drops deeper than 36 u
DROP_LIP_CLEAR_Z_U = 18.0       # vertical shaft at landing clears lip when take_z - hit_z >= 18 u
DROP_LIP_HORIZ_PUSH_U = 24.0    # horizontal push past takeoff along drop yaw when landing hits lip
DROP_LIP_Z_LIFT_U = 0.5         # start Z lift (+0.5 u) matching ground trace epsilon
DROP_LIP_LAND_Z_PAD_U = 2.0     # vertical trace end pad above landing ground (+2.0 u)
DROP_LIP_HORIZ_MIN_FRAC = 0.99  # horizontal 24 u push must clear cleanly (frac >= 0.99)


def eval_drop_lip_vertical_clear(take_z, land_z, frac, allsolid, startsolid):
    """True when a vertical standing hull trace at landing clears the takeoff lip by >= 18 u."""
    tz = np.asarray(take_z, dtype=np.float64)
    lz = np.asarray(land_z, dtype=np.float64)
    z0 = tz + float(DROP_LIP_Z_LIFT_U)
    z1 = lz + float(DROP_LIP_LAND_Z_PAD_U)
    hit_z = z0 + (z1 - z0) * np.asarray(frac, dtype=np.float64)
    return (
        (~np.asarray(allsolid, dtype=bool))
        & (~np.asarray(startsolid, dtype=bool))
        & ((tz - hit_z) >= float(DROP_LIP_CLEAR_Z_U))
    )


def eval_drop_lip_horiz_clear(frac, allsolid, startsolid):
    """True when the 24 u horizontal lip-clear push along drop yaw clears solid walls."""
    return (
        (~np.asarray(allsolid, dtype=bool))
        & (~np.asarray(startsolid, dtype=bool))
        & (np.asarray(frac, dtype=np.float64) >= float(DROP_LIP_HORIZ_MIN_FRAC))
    )
