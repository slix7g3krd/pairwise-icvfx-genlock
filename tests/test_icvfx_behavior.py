"""六个修复项的行为测试：默认场景是坏场景，修复路径必须收敛。"""

import json

import graphics.icvfx as mod


def test_track_render_sync_extrapolates_full_latency():
    result = mod.track_render_sync()
    # 默认场景 23.976p：跟踪 2 帧 + 渲染 1 帧 = 3 帧总延迟。
    assert result["synced"] is True
    assert result["latency_frames"] > 0
    assert result["residual_frames"] <= 0.5
    assert result["edge_slide_px"] == 0.0
    assert result["before"]["residual_frames"] > 0
    assert result["before"]["edge_slide_px"] > 1.0


def test_track_render_sync_detects_overcompensation_and_prediction_error():
    under = mod.track_render_sync({"predictive_frames": 1})
    over = mod.track_render_sync({"predictive_frames": 5})
    noisy = mod.track_render_sync({"prediction_error_frames": 1})
    assert under["synced"] is False and under["residual_frames"] > 0.5
    assert over["synced"] is False and over["residual_frames"] > 0.5
    assert noisy["synced"] is False
    assert mod.track_render_sync()["synced"] is True


def test_genlock_band_scrolls_before_lock_and_disappears_after():
    cfg = {"frames": 4, "genlock": {"phase_offset_deg": 90}}
    before = mod.genlock_phase_lock(cfg)["before"]
    assert before["banding"] is True
    # 未锁定时黑带逐帧位置不同（24000/1001 与 3840 Hz 非整数倍）。
    assert len(set(before["band_positions"])) == 4
    assert before["band_sweep_px"] > 100

    after = mod.genlock_phase_lock(cfg)
    assert after["locked"] is True
    assert after["banding"] is False
    assert after["band_positions"] == []
    assert after["phase_error_deg"] == 0.0
    assert after["scan_direction_matched"] is True
    assert after["scroll_direction"] == "aligned"
    assert after["scroll_direction_before"] == "opposed"


def test_genlock_reports_unreachable_lock_when_refresh_cannot_be_tuned():
    result = mod.genlock_phase_lock(
        {"genlock": {"shutter_angle_deg": 90, "led_refresh_hz": 1000.0}}
    )
    assert result["refresh_tunable"] is False
    assert result["locked"] is False
    assert result["banding"] is True
    assert "genlock_phase_lock" in mod.validate_icvfx(
        {"genlock": {"shutter_angle_deg": 90, "led_refresh_hz": 1000.0}}
    )["failures"]


def test_color_pipeline_linearizes_wall_and_matches_camera_log():
    result = mod.color_pipeline_unify()
    assert result["unified"] is True
    assert result["wall"]["assumed_sdr"] is False
    assert result["wall"]["linearized"] is True
    assert result["camera"]["matched"] is True
    # 18% 线性光在 Rec.709 下约编码为 0.409；按 EOTF 反解回来应回到 0.18。
    anchor = result["grey_anchor"]
    assert 0.40 < anchor["sdr_code"] < 0.42
    assert 0.17 < anchor["scene_linear"] < 0.19
    # 编码 0.18 的墙面像素实际只发约 4.75% 线性光——这正是“把墙当 SDR”
    # 时不线性化会造成的偏差。
    gray = next(row for row in result["stage_values"] if row["sdr_code"] == 0.18)
    assert 0.045 < gray["scene_linear"] < 0.05
    for row in result["stage_values"]:
        assert abs(row["display_code_roundtrip"] - row["sdr_code"]) < 1e-4
    # 去溢色后色差显著下降且落在验收阈值内。
    assert result["color_delta_e_before"] > result["color_delta_e"]
    assert result["color_delta_e"] <= 1.0


def test_wall_seam_joint_calib_converges_all_walls_to_common_target():
    result = mod.wall_seam_joint_calib()
    assert result["joint"] is True
    assert result["wall_count"] == 3
    assert result["seam_delta_pct_before"] > 1.0
    assert result["seam_delta_pct"] <= 0.5
    assert result["exposure_breathing"]["after_hz"] == 0.0
    assert result["exposure_breathing"]["locked"] is True
    for wall in result["walls"]:
        assert wall["calibrated_brightness_nits"] == result["target"]["brightness_nits"]
        assert wall["calibrated_cct_k"] == result["target"]["cct_k"]


def test_wall_seam_gain_compensates_measured_brightness():
    walls = [
        {"id": "a", "brightness_nits": 800.0, "cct_k": 5600.0, "gain": 0.9},
        {"id": "b", "brightness_nits": 1200.0, "cct_k": 6400.0, "gain": 1.0},
    ]
    result = mod.wall_seam_joint_calib({"walls": walls})
    target = result["target"]["brightness_nits"]
    measured = [800.0 * 0.9, 1200.0 * 1.0]
    # 每块墙的实测亮度乘联合增益都应落到同一目标亮度。
    for wall, value in zip(result["walls"], measured):
        assert wall["before"]["brightness_nits"] == round(value, 3)
        assert abs(wall["joint_gain"] * value - target) < 1e-3
        assert wall["calibrated_brightness_nits"] == target
    # 更暗的墙需要更高增益。
    assert result["walls"][0]["joint_gain"] > result["walls"][1]["joint_gain"]
    # 偏暖墙（5600K < 目标）应减红加蓝。
    warm_rgb = result["walls"][0]["rgb_gain"]
    assert warm_rgb[0] < 1.0 < warm_rgb[2]
    # 联合目标取实测均值而非标称均值。
    assert abs(target - sum(measured) / 2.0) < 1e-6


def test_lens_change_invalidates_offline_calibration():
    result = mod.lens_calib_invalidate()
    assert result["lens_changed"] is True
    assert result["invalidated"] is True
    assert result["recalibrated"] is True
    assert result["distortion_source"] == "recalibrated_online"
    assert result["reprojection_error_before_px"] > 1.0
    assert result["reprojection_error_px"] <= 1.0
    # 50mm 在 36mm 传感器、3840 宽画面上 fx ≈ 5333。
    assert 5300 < result["intrinsics"]["fx"] < 5400


def test_lens_unchanged_keeps_calibration():
    cfg = {"lens": {"calibration_lens_id": "lens-B", "calibrated_focal_mm": 50.0}}
    result = mod.lens_calib_invalidate(cfg)
    assert result["lens_changed"] is False
    assert result["invalidated"] is False
    assert result["status"] == "valid"
    assert result["reprojection_error_px"] <= 1.0


def test_parallax_compensation_removes_latency_baseline():
    result = mod.parallax_compensate()
    assert result["compensated"] is True
    assert result["offset_before_px"] > 1.0
    assert result["residual_px"] <= 1.0
    assert result["correction"]["horizontal_px"] > 0
    # 视差与同步残差保持一致：同步锁住后不应再有残余位移。
    sync = mod.track_render_sync()
    assert result["baseline_m"] == 0.0
    assert sync["residual_frames"] == 0.0


def test_parallax_scales_with_depth_and_focal_length():
    near = mod.parallax_compensate({"parallax": {"depth_m": 4.0}})
    far = mod.parallax_compensate({"parallax": {"depth_m": 16.0}})
    assert near["offset_before_px"] > far["offset_before_px"]


def test_pipeline_runs_end_to_end():
    session = mod.load_icvfx(5)
    assert session["_kind"] == "icvfx_session"
    frame = mod.render_wall(session)
    assert frame["frame"] == 5
    assert frame["rendered"] is True
    assert frame["genlock_locked"] is True
    assert frame["color_unified"] is True
    assert frame["seams_calibrated"] is True
    assert frame["lens_valid"] is True

    presented = mod.present_icvfx(session)
    assert presented["presented"] is True
    assert presented["dropped_frames"] == 0
    assert presented["frame"] == 5

    validation = mod.validate_icvfx(session)
    assert validation["valid"] is True
    assert validation["failures"] == []
    assert validation["summary"] == {"total": 6, "passed": 6, "failed": 0}


def test_fallback_holds_safe_state_when_sync_is_lost():
    cfg = {"prediction_error_frames": 1.0}
    fallback = mod.fallback_icvfx(cfg)
    assert fallback["fallback"] is True
    assert fallback["state"] == "safe_hold"
    assert "track_render_sync" in fallback["triggers"]
    assert "hold_last_good_frame" in fallback["actions"]

    nominal = mod.fallback_icvfx()
    assert nominal["fallback"] is False
    assert nominal["state"] == "nominal"
    assert nominal["actions"] == []


def test_audit_and_determinism_are_reproducible():
    first = mod.audit_icvfx(7)
    second = mod.audit_icvfx(7)
    assert first["status"] == "pass"
    assert first["signature"] == second["signature"]
    assert [event["stage"] for event in first["events"]] == list(mod.SUBSYSTEM_LABELS)

    determinism = mod.determinism_icvfx(7)
    assert determinism["deterministic"] is True
    assert determinism["first_digest"] == determinism["second_digest"]


def test_all_outputs_are_json_serializable():
    for name in mod.__all__:
        result = getattr(mod, name)(1)
        encoded = json.dumps(result, ensure_ascii=False, sort_keys=True)
        assert encoded
        assert json.loads(encoded)
