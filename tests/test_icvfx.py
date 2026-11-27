import pytest
import graphics.icvfx as mod

CASES = [
    ("track_render_sync", (1,)),
    ("genlock_phase_lock", (1,)),
    ("color_pipeline_unify", (1,)),
    ("wall_seam_joint_calib", (1,)),
    ("lens_calib_invalidate", (1,)),
    ("parallax_compensate", (1,)),
    ("load_icvfx", (1,)),
    ("track_camera", (1,)),
    ("render_wall", (1,)),
    ("present_icvfx", (1,)),
    ("validate_icvfx", (1,)),
    ("metrics_icvfx", (1,)),
    ("audit_icvfx", (1,)),
    ("fallback_icvfx", (1,)),
    ("determinism_icvfx", (1,)),
]

@pytest.mark.parametrize("fn_name,args", CASES)
def test_contract(fn_name, args):
    fn = getattr(mod, fn_name)
    assert fn(*args) is not None
