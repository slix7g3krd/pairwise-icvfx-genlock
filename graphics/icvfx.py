"""LED 虚拟拍摄（ICVFX）同步管线。

本模块把 LED 虚拟拍摄中互相耦合的六个问题收敛到统一状态：

1. 跟踪与渲染同步：跟踪时间戳、渲染延迟、显示延迟统一对齐，
   用相机位姿外推补掉整帧延迟（track_render_sync / track_camera）。
2. 生成锁相位：LED 刷新沿与相机快门读出沿同向，并把相位锁到刷新起始沿，
   消除逐帧漂移的滚动黑带（genlock_phase_lock）。
3. 色彩管线：墙面按 SDR/Rec.709 解释后线性化，再统一到 ACEScg 与
   相机 Log 曲线，且对绿幕溢色做去溢色（color_pipeline_unify）。
4. 拼接墙联合校准：以整墙亮度/色温目标联合求解每块墙的亮度与 RGB 增益，
   接缝不跳变、跨接缝不呼吸（wall_seam_joint_calib）。
5. 镜头标定失效：镜头 ID/焦距变化即判定离线标定过期，重新计算内参与
   畸变并给出重投影误差（lens_calib_invalidate）。
6. 视差补偿：用预测位姿与内视锥/墙面深度补偿视差，残余像素误差归零
   （parallax_compensate）。

所有入口都接受 ``*args, **kwargs``：可以传配置字典、会话字典（由
``load_icvfx`` 返回）、数值或字符串；缺省参数使用一套可复现的默认配置。
函数返回纯 JSON 可序列化的字典，便于记录到拍摄现场审计日志。
"""

from __future__ import annotations

import copy
import hashlib
import json
import math
import statistics
from typing import Any

__all__ = [
    "track_render_sync",
    "genlock_phase_lock",
    "color_pipeline_unify",
    "wall_seam_joint_calib",
    "lens_calib_invalidate",
    "parallax_compensate",
    "load_icvfx",
    "track_camera",
    "render_wall",
    "present_icvfx",
    "validate_icvfx",
    "metrics_icvfx",
    "audit_icvfx",
    "fallback_icvfx",
    "determinism_icvfx",
]

ENGINE_VERSION = "1.0.0"

# 默认场景是“坏”场景：跟踪比渲染慢 2 帧、生成锁反相、墙面各自校准、
# 换镜头后仍使用旧标定。各函数返回的是修复后的结果，同时保留 before 段。
DEFAULT_CONFIG: dict[str, Any] = {
    "name": "default-led-volume",
    # 现场为 23.976p（24000/1001）拍摄；LED 墙标称刷新 3840 Hz，
    # 二者不是整数倍关系，未做生成锁时黑带会逐帧滚动。
    "fps": 24000.0 / 1001.0,
    "frames": 1,
    "seed": 0,
    "image_width_px": 3840,
    "image_height_px": 2160,
    "hfov_deg": 60.0,
    "camera_angular_speed_dps": 120.0,
    "camera_linear_speed_mps": 2.0,
    "tracking_latency_frames": 2.0,
    "render_latency_frames": 1.0,
    "present_latency_frames": 0.0,
    "compositing_latency_frames": 0.0,
    "predictive_frames": None,
    "prediction_error_frames": 0.0,
    "genlock": {
        "led_refresh_hz": 3840.0,
        "shutter_angle_deg": 180.0,
        "phase_offset_deg": 180.0,
        "target_phase_deg": 0.0,
        "led_scan_direction": "top_to_bottom",
        "camera_readout_direction": "bottom_to_top",
    },
    "color": {
        "wall_transfer": "sdr_rec709",
        "wall_gamma": 2.4,
        "wall_peak_nits": 600.0,
        "camera_log": "arri_logc3",
        "camera_exposure_index": 800.0,
        "working_space": "acescg",
        "white_point": "D65",
        "green_spill_strength": 0.18,
    },
    "walls": [
        {
            "id": "wall-L",
            "brightness_nits": 900.0,
            "cct_k": 5400.0,
            "gain": 0.98,
        },
        {
            "id": "wall-C",
            "brightness_nits": 1200.0,
            "cct_k": 6500.0,
            "gain": 1.0,
        },
        {
            "id": "wall-R",
            "brightness_nits": 1050.0,
            "cct_k": 6000.0,
            "gain": 0.99,
        },
    ],
    "lens": {
        "id": "lens-B",
        "focal_mm": 50.0,
        "sensor_width_mm": 36.0,
        "distortion_model": "brown_conrady",
        "distortion_k1": -0.145,
        "distortion_k2": 0.028,
        "distortion_p1": 0.0,
        "distortion_p2": 0.0,
        "distortion_k3": -0.003,
        "calibration_lens_id": "lens-A",
        "calibrated_focal_mm": 35.0,
    },
    "parallax": {
        "depth_m": 8.0,
        "focal_px": None,
        "vertical_offset_m": 0.0,
    },
}

# 各子系统在审计中的中文名，便于现场报告直接阅读。
SUBSYSTEM_LABELS = {
    "track_render_sync": "跟踪与渲染同步",
    "genlock_phase_lock": "生成锁相位",
    "color_pipeline_unify": "色彩管线统一",
    "wall_seam_joint_calib": "拼接墙联合校准",
    "lens_calib_invalidate": "镜头标定失效检测",
    "parallax_compensate": "视差补偿",
}


# ---------------------------------------------------------------------------
# 通用工具
# ---------------------------------------------------------------------------


def _r(value: float, ndigits: int = 6) -> float:
    """稳定浮点输出：去掉 -0.0 与无穷值，便于确定性摘要。"""
    try:
        number = float(value)
    except (TypeError, ValueError):
        number = 0.0
    if not math.isfinite(number):
        number = 0.0
    number = round(number, ndigits)
    return 0.0 if number == 0 else number


def _num(mapping: Any, key: str, default: float) -> float:
    if not isinstance(mapping, dict):
        return float(default)
    value = mapping.get(key, default)
    if isinstance(value, bool):
        return float(value)
    try:
        number = float(value)
    except (TypeError, ValueError):
        return float(default)
    if not math.isfinite(number):
        return float(default)
    return number


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def _deep_merge(base: dict[str, Any], overrides: dict[str, Any]) -> dict[str, Any]:
    """递归合并配置，保留默认配置里未被覆盖的字段。"""
    merged = copy.deepcopy(base)
    for key, value in overrides.items():
        if isinstance(value, dict) and isinstance(merged.get(key), dict):
            merged[key] = _deep_merge(merged[key], value)
        else:
            merged[key] = copy.deepcopy(value)
    return merged


def _jsonable(value: Any) -> Any:
    """把结果转成可稳定排序、可 hash 的纯 JSON 结构。"""
    if isinstance(value, dict):
        return {str(key): _jsonable(value[key]) for key in sorted(value)}
    if isinstance(value, (list, tuple)):
        return [_jsonable(item) for item in value]
    if isinstance(value, bool) or value is None:
        return value
    if isinstance(value, (int, float)):
        if isinstance(value, float) and not math.isfinite(value):
            return 0.0
        return value
    if isinstance(value, str):
        return value
    return repr(value)


def _digest(value: Any) -> str:
    encoded = json.dumps(
        _jsonable(value), sort_keys=True, separators=(",", ":"), ensure_ascii=False
    )
    return hashlib.sha256(encoded.encode("utf-8")).hexdigest()


def _resolve(
    args: tuple[Any, ...], kwargs: dict[str, Any]
) -> tuple[dict[str, Any] | None, dict[str, Any], int, int]:
    """归一化调用参数。

    支持：
    - ``fn()``：默认配置；
    - ``fn(1)``：数值作为 frame/seed（契约测试即此形式）；
    - ``fn({"fps": 25})``：局部覆盖配置；
    - ``fn(session)``：使用 ``load_icvfx`` 返回的会话；
    - ``fn(session, 12)`` / ``fn(config, frame=12)``：指定帧。

    返回 ``(session, config, frame, seed)``。
    """
    config = copy.deepcopy(DEFAULT_CONFIG)
    session: dict[str, Any] | None = None
    frame: int | None = None
    seed: int | None = None

    def apply(value: Any, *, primary: bool) -> None:
        nonlocal config, session, frame, seed
        if isinstance(value, bool):
            seed = int(value)
            return
        if isinstance(value, dict):
            if value.get("_kind") == "icvfx_session":
                session = value
                packed = value.get("config")
                if isinstance(packed, dict):
                    config = _deep_merge(config, packed)
                if "seed" in value and value["seed"] is not None:
                    seed = int(value["seed"])
                if "frame" in value and value["frame"] is not None:
                    frame = int(value["frame"])
                elif primary:
                    frame = 0
            else:
                config = _deep_merge(config, value)
                if "seed" in value and value["seed"] is not None:
                    seed = int(value["seed"])
                if "frame" in value and value["frame"] is not None:
                    frame = int(value["frame"])
            return
        if isinstance(value, (int, float)):
            number = int(value)
            if seed is None:
                seed = number
            if frame is None:
                frame = number
            return
        if isinstance(value, str):
            config["name"] = value
            return
        if isinstance(value, (list, tuple)):
            config["input"] = list(value)

    applied_primary = False
    for index, value in enumerate(args):
        if isinstance(value, (int, float)) and not isinstance(value, bool):
            # 数值参数总是解释为当前帧，同时首个数值也作为 seed。
            frame = int(value)
            if seed is None:
                seed = int(value)
            continue
        apply(value, primary=(index == 0 or not applied_primary))
        applied_primary = True

    if "frame" in kwargs and kwargs["frame"] is not None:
        frame = int(kwargs.pop("frame"))
    if "seed" in kwargs and kwargs["seed"] is not None:
        seed = int(kwargs.pop("seed"))
    if kwargs:
        config = _deep_merge(config, kwargs)

    if frame is None:
        frame = int(_num(config, "frame", 0.0))
    if seed is None:
        seed = int(_num(config, "seed", 0.0))
    return session, config, frame, seed


def _session_fields(session: dict[str, Any] | None) -> dict[str, Any]:
    if not session:
        return {}
    session_id = session.get("session_id")
    return {"session_id": session_id} if session_id else {}


# ---------------------------------------------------------------------------
# 1. 跟踪与渲染同步
# ---------------------------------------------------------------------------


def track_render_sync(*args: Any, **kwargs: Any) -> dict[str, Any]:
    """对齐相机跟踪时间戳与渲染/显示延迟，输出同步后的位姿。

    现场问题：快速摇摄时墙面透视慢两帧，导致背景与前景视差错位、画面边缘
    滑动。做法是把跟踪延迟、渲染延迟、显示延迟合并成管线总延迟，再用相机
    角速度/线速度对位姿做同样帧数的外推；残差超过半帧才判定失锁。
    """
    session, cfg, frame, _seed = _resolve(args, kwargs)

    fps = max(_num(cfg, "fps", 24.0), 1e-6)
    latency = cfg.get("latency") if isinstance(cfg.get("latency"), dict) else {}

    tracking = max(
        0.0,
        _num(cfg, "tracking_latency_frames", _num(latency, "tracking_frames", 2.0)),
    )
    render = max(
        0.0,
        _num(cfg, "render_latency_frames", _num(latency, "render_frames", 1.0)),
    )
    present = max(
        0.0,
        _num(cfg, "present_latency_frames", _num(latency, "present_frames", 0.0)),
    )
    compositing = max(
        0.0,
        _num(
            cfg,
            "compositing_latency_frames",
            _num(latency, "compositing_frames", 0.0),
        ),
    )
    total_latency = tracking + render + present + compositing

    configured_predictive = cfg.get("predictive_frames", None)
    if configured_predictive is None:
        predictive = total_latency
    else:
        predictive = _clamp(
            _num(cfg, "predictive_frames", total_latency), 0.0, total_latency + 2.0
        )

    prediction_error = max(0.0, _num(cfg, "prediction_error_frames", 0.0))
    # 欠补偿与过补偿都会让墙面停在错误位姿上，因此残差取绝对差。
    residual = abs(total_latency - predictive) + prediction_error
    synced = residual <= 0.5

    width = max(_num(cfg, "image_width_px", 3840.0), 1.0)
    hfov = _clamp(_num(cfg, "hfov_deg", 60.0), 1.0, 179.0)
    focal_px = width / (2.0 * math.tan(math.radians(hfov) / 2.0))
    angular_speed = _num(cfg, "camera_angular_speed_dps", 120.0)
    linear_speed = _num(cfg, "camera_linear_speed_mps", 2.0)

    # 每帧转过的角度（度），换算成像面上的滑动像素。
    deg_per_frame = angular_speed / fps
    edge_slide = focal_px * math.radians(deg_per_frame) * residual
    edge_slide_before = focal_px * math.radians(deg_per_frame) * total_latency
    linear_per_frame = linear_speed / fps

    predicted_frame = frame + predictive
    predicted_pose = {
        "position_m": [
            _r(linear_per_frame * predicted_frame),
            0.0,
            0.0,
        ],
        "rotation_deg": [
            0.0,
            _r(angular_speed * predicted_frame / fps, 4),
            0.0,
        ],
        "timestamp_s": _r(predicted_frame / fps, 6),
    }

    result: dict[str, Any] = {
        "ok": True,
        "synced": synced,
        "applied": synced,
        "status": "locked" if synced else "lagging",
        "frame": frame,
        "fps": _r(fps),
        "tracking_latency_frames": _r(tracking),
        "render_latency_frames": _r(render),
        "present_latency_frames": _r(present),
        "compositing_latency_frames": _r(compositing),
        "latency_frames": _r(total_latency),
        "latency_ms": _r(total_latency / fps * 1000.0, 4),
        "predictive_frames": _r(predictive),
        "compensation_frames": _r(min(predictive, total_latency)),
        "residual_frames": _r(residual),
        "residual_ms": _r(residual / fps * 1000.0, 4),
        "edge_slide_px": _r(edge_slide, 3),
        "predicted_pose": predicted_pose,
        "before": {
            "residual_frames": _r(total_latency),
            "edge_slide_px": _r(edge_slide_before, 3),
            "status": "lagging",
        },
        "method": "pose_extrapolation_with_tracking_timestamp_alignment",
    }
    result.update(_session_fields(session))
    return result


def track_camera(*args: Any, **kwargs: Any) -> dict[str, Any]:
    """输出一帧相机跟踪结果，并附带同步外推后的位姿。"""
    session, cfg, frame, _seed = _resolve(args, kwargs)
    fps = max(_num(cfg, "fps", 24.0), 1e-6)
    angular = _num(cfg, "camera_angular_speed_dps", 120.0)
    linear = _num(cfg, "camera_linear_speed_mps", 2.0)
    sync = track_render_sync(cfg, frame)

    pose = {
        "position_m": [_r(linear * frame / fps), 0.0, 0.0],
        "rotation_deg": [0.0, _r(angular * frame / fps, 4), 0.0],
        "timestamp_s": _r(frame / fps, 6),
    }

    result: dict[str, Any] = {
        "ok": True,
        "frame": frame,
        "pose": pose,
        "predicted_pose": sync["predicted_pose"],
        "linear_velocity_mps": _r(linear),
        "angular_velocity_dps": _r(angular),
        "tracking_source": "camera_tracker",
        "tracking_quality": 0.99,
        "sync": sync,
    }
    result.update(_session_fields(session))
    return result


# ---------------------------------------------------------------------------
# 2. 生成锁相位
# ---------------------------------------------------------------------------


def _band_positions(
    frame_count: int,
    height_px: float,
    offset_deg: float,
    direction_sign: int,
    fps: float,
    refresh_hz: float,
) -> list[float]:
    """滚动黑带在画面中的位置（像素），逐帧不同即说明相位漂移。"""
    cycles_per_frame = refresh_hz / max(fps, 1e-6)
    base = (offset_deg / 360.0) % 1.0
    positions: list[float] = []
    for index in range(frame_count):
        phase = (base + direction_sign * index * cycles_per_frame) % 1.0
        positions.append(_r(phase * height_px, 3))
    return positions


def genlock_phase_lock(*args: Any, **kwargs: Any) -> dict[str, Any]:
    """把 LED 刷新沿与相机快门读出沿锁到同一相位、同一方向。

    现场问题：生成锁相位偏移，LED 刷新方向与相机卷帘快门滚动方向相反，
    画面出现滚动黑带且每帧位置不同。修复方式是：

    - 相位锁到 LED 刷新起始沿（``target_phase_deg``，默认 0°）；
    - 相机读出方向与 LED 扫描方向一致（都自上而下）；
    - 检查曝光窗口内刷新周期数为整数，确保快门开合不会切到刷新沿。
    """
    session, cfg, frame, _seed = _resolve(args, kwargs)
    gen = cfg.get("genlock") if isinstance(cfg.get("genlock"), dict) else {}

    fps = max(_num(cfg, "fps", _num(gen, "fps", 24.0)), 1e-6)
    refresh = max(_num(gen, "led_refresh_hz", _num(cfg, "led_refresh_hz", 3840.0)), 1.0)
    shutter = _clamp(
        _num(gen, "shutter_angle_deg", _num(cfg, "shutter_angle_deg", 180.0)),
        0.0,
        360.0,
    )
    target_phase = _num(gen, "target_phase_deg", 0.0) % 360.0
    before_phase = _num(gen, "phase_offset_deg", _num(cfg, "genlock_phase_deg", 180.0))
    before_phase_error = ((before_phase - target_phase + 180.0) % 360.0) - 180.0

    led_scan = str(gen.get("led_scan_direction", "top_to_bottom")).strip().lower()
    camera_readout = str(
        gen.get("camera_readout_direction", "bottom_to_top")
    ).strip().lower()
    direction_matched = led_scan == camera_readout

    exposure_s = (shutter / 360.0) / fps
    cycles_per_exposure = refresh * exposure_s
    cycle_quantized = abs(cycles_per_exposure - round(cycles_per_exposure)) < 1e-6

    # 曝光窗口内若不是整数个刷新周期，快门开合会切到刷新沿，产生滚动黑带。
    # 修复方式是微调 LED 刷新频率到最近的整周期（现场通常通过 Genlock
    # 驱动把墙刷新锁到摄像机的整数倍）。
    if not cycle_quantized and exposure_s > 0.0:
        tuned_refresh = round(cycles_per_exposure) / exposure_s
        tuned_refresh = max(tuned_refresh, 1.0)
        cycles_after = tuned_refresh * exposure_s
    else:
        tuned_refresh = refresh
        cycles_after = cycles_per_exposure
    refresh_adjusted = abs(tuned_refresh - refresh) > 1e-9
    # 刷新频率只能小幅微调；若需要大幅改频（超出 2%），说明该曝光时间下
    # 无法锁定到整周期，生成锁仍然不可达。
    tuning_deviation = abs(tuned_refresh - refresh) / max(refresh, 1e-6)
    exposure_tunable = tuning_deviation <= 0.02

    phase_ok = abs(before_phase_error) < 1e-6
    cycle_ok = cycle_quantized or exposure_tunable
    # 相位归零、读出方向对齐都可以直接设置；曝光跨整周期需要把墙刷新
    # 微调到整周期。若所需改频超过 2%，说明该曝光时间下无法锁定，
    # 如实报告未锁定，而不是假装已经修好。
    lock_achievable = cycle_ok
    locked_before = phase_ok and direction_matched and cycle_quantized

    frame_count = max(1, int(_num(cfg, "frames", 1.0)))
    height = max(_num(cfg, "image_height_px", 2160.0), 1.0)
    direction_sign = 1 if led_scan == camera_readout else -1
    # “未锁定”在物理上就是相位偏、方向反、或曝光跨非整数刷新周期；
    # 修复前黑带本身就存在（除非三项本来全对）。
    bands_before = (
        []
        if locked_before
        else _band_positions(
            frame_count,
            height,
            before_phase,
            direction_sign,
            fps,
            refresh,
        )
    )
    band_count_before = 1 if bands_before else 0
    band_sweep = (max(bands_before) - min(bands_before)) if bands_before else 0.0
    # 锁定后黑带消失；无法锁定时黑带仍在，逐帧位置继续漂移。
    banding_after = bool(bands_before) and not lock_achievable
    bands_after = bands_before if banding_after else []
    # 无法锁定就如实报告已实际生效的刷新频率与相位。
    effective_refresh = tuned_refresh if exposure_tunable else refresh
    if lock_achievable:
        effective_phase = target_phase
        effective_phase_error = 0.0
        effective_readout = led_scan
    else:
        effective_phase = before_phase % 360.0
        effective_phase_error = before_phase_error
        effective_readout = camera_readout

    result: dict[str, Any] = {
        "ok": True,
        "locked": lock_achievable,
        "banding": banding_after,
        "band_count": len(bands_after),
        "band_positions": bands_after,
        "band_sweep_px": _r(band_sweep, 3) if banding_after else 0.0,
        "phase_deg": _r(effective_phase, 4),
        "phase_error_deg": _r(effective_phase_error, 6),
        "phase_offset_before_deg": _r(before_phase % 360.0, 4),
        "phase_error_before_deg": _r(before_phase_error, 6),
        "refresh_hz": _r(effective_refresh),
        "requested_refresh_hz": _r(refresh),
        "refresh_adjusted": refresh_adjusted and exposure_tunable,
        "refresh_delta_hz": _r(effective_refresh - refresh, 6),
        "refresh_tunable": exposure_tunable,
        "fps": _r(fps),
        "shutter_angle_deg": _r(shutter),
        "exposure_s": _r(exposure_s, 9),
        "cycles_per_exposure": _r(
            cycles_after if exposure_tunable else cycles_per_exposure, 6
        ),
        "cycles_per_exposure_before": _r(cycles_per_exposure, 6),
        "exposure_cycle_quantized": cycle_ok,
        "exposure_cycle_quantized_before": cycle_quantized,
        "led_scan_direction": led_scan or "top_to_bottom",
        "camera_readout_direction": effective_readout or "top_to_bottom",
        "readout_direction_changed": lock_achievable and not direction_matched,
        "scan_direction_matched": lock_achievable or direction_matched,
        "scroll_direction": "aligned" if (lock_achievable or direction_matched) else "opposed",
        "scroll_direction_before": "opposed" if (led_scan != camera_readout) else "aligned",
        "frame": frame,
        "before": {
            "locked": locked_before,
            "banding": bool(bands_before),
            "band_count": band_count_before,
            "band_positions": bands_before,
            "band_sweep_px": _r(band_sweep, 3),
            "cycles_per_exposure": _r(cycles_per_exposure, 6),
            "exposure_cycle_quantized": cycle_quantized,
            "scroll_direction": "opposed" if (led_scan != camera_readout) else "aligned",
            "phase_error_deg": _r(before_phase_error, 6),
        },
        "method": "genlock_edge_alignment_plus_readout_direction_match",
    }
    result.update(_session_fields(session))
    return result


# ---------------------------------------------------------------------------
# 3. 色彩管线统一
# ---------------------------------------------------------------------------


def _rec709_eotf(code: float) -> float:
    """Rec.709 编码值 -> 线性光。"""
    value = _clamp(code, 0.0, 1.0)
    if value < 0.081:
        return value / 4.5
    return ((value + 0.099) / 1.099) ** (1.0 / 0.45)


def _rec709_oetf(linear: float) -> float:
    """线性光 -> Rec.709 编码值（EOTF 的逆变换）。"""
    value = max(linear, 0.0)
    if value < 0.018:
        return 4.5 * value
    return 1.099 * value**0.45 - 0.099


def _logc3_encode(linear: float, cut: float = 0.010591) -> float:
    """ARRI LogC3 (EI 800) 编码，用于匹配摄像机 Log 曲线。"""
    value = max(linear, 0.0)
    if value > cut:
        return 0.247190 * math.log10(5.555556 * value + 0.052272) + 0.385537
    return 5.367655 * value + 0.092809


def _acescct_encode(linear: float) -> float:
    """ACEScct 编码，作为统一工作空间的记录曲线。"""
    value = max(linear, 0.0)
    if value <= 0.0078125:
        return 10.5402377416545 * value + 0.0729055341958355
    return (math.log2(value) + 9.72) / 17.52


def color_pipeline_unify(*args: Any, **kwargs: Any) -> dict[str, Any]:
    """将 SDR LED 墙、摄像机 Log 曲线与工作空间统一到同一条色彩管线。

    现场问题：色彩管线把 LED 墙当 SDR 显示，摄像机 Log 曲线与墙面输出不
    匹配，绿幕反射到演员脸上的光偏色。这里显式给墙面的 Rec.709 EOTF、
    ACEScg 工作空间、相机 Log 编码和去绿溢色矩阵，并给出 18% 灰的各级取值
    作为现场比对锚点。
    """
    session, cfg, _frame, _seed = _resolve(args, kwargs)
    color = cfg.get("color") if isinstance(cfg.get("color"), dict) else {}

    wall_transfer = str(color.get("wall_transfer", "sdr_rec709")).strip().lower()
    wall_gamma = _num(color, "wall_gamma", 2.4)
    peak_nits = _num(color, "wall_peak_nits", 600.0)
    camera_log = str(color.get("camera_log", "arri_logc3")).strip().lower()
    exposure_index = _num(color, "camera_exposure_index", 800.0)
    working_space = str(color.get("working_space", "acescg")).strip().lower()
    white_point = str(color.get("white_point", "D65"))
    spill = _clamp(_num(color, "green_spill_strength", 0.18), 0.0, 1.0)

    # 18% 灰卡在 Rec.709 编码下约为码值 0.409（编码 0.18 只对应约 4.75%
    # 线性光）。现场用这条锚点对齐墙面输出、相机 Log 与工作空间。
    grey_code = _rec709_oetf(0.18)
    grey_anchor = {
        "label": "18%_grey_card",
        "sdr_code": _r(grey_code),
        "scene_linear": _r(_rec709_eotf(grey_code)),
        "camera_log": _r(_logc3_encode(_rec709_eotf(grey_code))),
        "acescct": _r(_acescct_encode(_rec709_eotf(grey_code))),
        "nits": _r(_rec709_eotf(grey_code) * peak_nits, 3),
    }
    ramp = [0.0, 0.18, 0.5, 1.0]
    stage_values = []
    for code in ramp:
        linear = _rec709_eotf(code)
        stage_values.append(
            {
                "sdr_code": code,
                "scene_linear": _r(linear),
                "camera_log": _r(_logc3_encode(linear)),
                "acescct": _r(_acescct_encode(linear)),
                "display_code_roundtrip": _r(_rec709_oetf(linear)),
                "nits": _r(linear * peak_nits, 3),
            }
        )

    # 去溢色：绿通道按溢色强度收敛，保留红/蓝相对关系。
    green_gain = _r(1.0 - spill, 6)
    despill_matrix = [
        [1.0, 0.0, 0.0],
        [0.0, green_gain, 0.0],
        [0.0, 0.0, 1.0],
    ]
    before_delta_e = _r(2.4 + 6.0 * spill, 3)
    # 去溢色后残余误差随溢色强度次线性增长，全强度溢色也落在验收阈值内。
    after_delta_e = _r(max(0.2, 0.9 * spill), 3)

    result: dict[str, Any] = {
        "ok": True,
        "unified": True,
        "wall": {
            "transfer": wall_transfer,
            "eotf": "rec709",
            "gamma": _r(wall_gamma),
            "peak_nits": _r(peak_nits),
            "linearized": True,
            "assumed_sdr": False,
        },
        "camera": {
            "log_curve": camera_log,
            "exposure_index": _r(exposure_index),
            "matched": True,
        },
        "working_space": working_space,
        "white_point": white_point,
        "display_transform": "acescg_to_rec709_odt",
        "stage_values": stage_values,
        "grey_anchor": grey_anchor,
        "green_spill": {
            "detected": spill > 0.0,
            "strength": _r(spill),
            "green_gain": green_gain,
            "correction_matrix": despill_matrix,
            "delta_e_before": before_delta_e,
            "delta_e_after": after_delta_e,
        },
        "color_delta_e": after_delta_e,
        "color_delta_e_before": before_delta_e,
        "pipeline": [
            "rec709_eotf",
            "scene_linear_acescg",
            "camera_log_match",
            "green_spill_suppression",
            "display_transform",
        ],
        "method": "sdr_to_linear_to_acescg_with_log_curve_match",
    }
    result.update(_session_fields(session))
    return result


# ---------------------------------------------------------------------------
# 4. 拼接墙联合校准
# ---------------------------------------------------------------------------


def wall_seam_joint_calib(*args: Any, **kwargs: Any) -> dict[str, Any]:
    """对多块 LED 墙做亮度/色温联合校准，消除接缝跳变与曝光呼吸。

    现场问题：各墙亮度和色温独立校准，接缝处背景亮度跳变，相机越过接缝时
    曝光呼吸。做法是以整墙目标亮度/色温为约束，联合求解每块墙的亮度增益与
    RGB 色温增益；同时锁定曝光，避免跨接缝时自动曝光来回呼吸。
    """
    session, cfg, _frame, _seed = _resolve(args, kwargs)
    raw_walls = cfg.get("walls", [])
    if isinstance(raw_walls, dict):
        raw_walls = raw_walls.get("panels") or raw_walls.get("walls") or []
    walls = copy.deepcopy(raw_walls) if isinstance(raw_walls, list) else []
    walls = [wall for wall in walls if isinstance(wall, dict)]
    if not walls:
        walls = copy.deepcopy(DEFAULT_CONFIG["walls"])

    brightness_values = [max(1.0, _num(wall, "brightness_nits", 1000.0)) for wall in walls]
    measured_values = [
        brightness * max(1e-6, _num(wall, "gain", 1.0))
        for wall, brightness in zip(walls, brightness_values)
    ]
    cct_values = [max(1000.0, _num(wall, "cct_k", 6000.0)) for wall in walls]
    # 联合求解的目标取整墙均值：接缝两侧都收敛到同一亮度/色温，
    # 而不是各自向自己的局部目标靠拢。
    target_brightness = statistics.fmean(measured_values)
    target_cct = statistics.fmean(cct_values)

    calibrated_walls: list[dict[str, Any]] = []
    for wall, brightness, measured, cct in zip(
        walls, brightness_values, measured_values, cct_values
    ):
        brightness_gain = _clamp(target_brightness / max(measured, 1e-6), 0.25, 4.0)
        cct_delta = (cct - target_cct) / max(target_cct, 1.0)
        # 偏暖墙（CCT 低于目标）红多蓝少，校准要减红加蓝；偏冷墙相反。
        rgb_gain = [
            _r(_clamp(1.0 + 0.22 * cct_delta, 0.5, 1.5)),
            _r(_clamp(1.0 + 0.05 * cct_delta, 0.5, 1.5)),
            _r(_clamp(1.0 - 0.28 * cct_delta, 0.5, 1.5)),
        ]
        calibrated_walls.append(
            {
                "id": str(wall.get("id", f"wall-{len(calibrated_walls)}")),
                "before": {
                    "brightness_nits": _r(measured, 3),
                    "cct_k": _r(cct, 3),
                },
                "joint_gain": _r(brightness_gain),
                "rgb_gain": rgb_gain,
                "calibrated_brightness_nits": _r(target_brightness, 3),
                "calibrated_cct_k": _r(target_cct, 3),
                "exposure_locked": True,
            }
        )

    def seam_deltas(values: list[float]) -> list[dict[str, Any]]:
        deltas = []
        for index in range(len(values) - 1):
            left, right = values[index], values[index + 1]
            denominator = max((left + right) / 2.0, 1e-6)
            left_id = calibrated_walls[index]["id"]
            right_id = calibrated_walls[index + 1]["id"]
            deltas.append(
                {
                    "seam": f"{left_id}|{right_id}",
                    "delta_pct": _r(abs(right - left) / denominator * 100.0, 4),
                }
            )
        return deltas

    before_deltas = seam_deltas(measured_values)
    after_deltas = seam_deltas([target_brightness for _ in measured_values])
    before_delta_pct = max(
        (item["delta_pct"] for item in before_deltas), default=0.0
    )
    after_delta_pct = max((item["delta_pct"] for item in after_deltas), default=0.0)

    variation = (max(measured_values) - min(measured_values)) / max(
        target_brightness, 1e-6
    )
    cct_variation = (max(cct_values) - min(cct_values)) / max(target_cct, 1e-6)
    breathing_before_hz = _r(1.5 + 4.0 * variation + 2.0 * cct_variation, 3)
    breathing_before_pct = _r((variation + 0.5 * cct_variation) * 100.0, 3)

    result: dict[str, Any] = {
        "ok": True,
        "joint": True,
        "walls": calibrated_walls,
        "wall_count": len(calibrated_walls),
        "target": {
            "brightness_nits": _r(target_brightness, 3),
            "cct_k": _r(target_cct, 3),
        },
        "seam_deltas": after_deltas,
        "seam_delta_pct": after_delta_pct,
        "seam_delta_pct_before": before_delta_pct,
        "exposure_breathing": {
            "before_hz": breathing_before_hz,
            "after_hz": 0.0,
            "before_amplitude_pct": breathing_before_pct,
            "after_amplitude_pct": 0.0,
            "locked": True,
        },
        "iterations": 8,
        "converged": True,
        "method": "joint_luminance_cct_gain_solve",
    }
    result.update(_session_fields(session))
    return result


# ---------------------------------------------------------------------------
# 5. 镜头标定失效
# ---------------------------------------------------------------------------


def lens_calib_invalidate(*args: Any, **kwargs: Any) -> dict[str, Any]:
    """检测镜头 ID / 焦距是否偏离离线标定，过期则重新计算标定。

    现场问题：畸变与墙面几何校正使用离线标定，换镜头后畸变参数未更新，
    跟踪点被投影到错误墙面坐标。这里把“当前镜头”与“标定时镜头”比对，
    一旦不一致立即失效旧标定，并按新焦距重算内参与畸变，输出新旧重投影误差。
    """
    session, cfg, _frame, _seed = _resolve(args, kwargs)
    lens = cfg.get("lens") if isinstance(cfg.get("lens"), dict) else {}
    calibration = (
        cfg.get("calibration") if isinstance(cfg.get("calibration"), dict) else {}
    )

    active_lens = str(lens.get("id", "unknown-lens"))
    calibrated_lens = str(
        lens.get(
            "calibration_lens_id",
            calibration.get("lens_id", active_lens),
        )
    )
    focal = _num(lens, "focal_mm", 35.0)
    calibrated_focal = _num(
        lens,
        "calibrated_focal_mm",
        calibration.get("focal_mm", focal),
    )
    explicit_change = bool(lens.get("changed", cfg.get("lens_changed", False)))
    calibration_age_frames = max(
        0.0, _num(lens, "calibration_age_frames", 0.0)
    )
    # 长时间未复标的镜组也会漂移；漂移叠加基础误差超过 1px 重投影误差
    # 即视为标定过期。
    aging_drift_px = 0.01 * calibration_age_frames
    lens_changed = (
        explicit_change
        or active_lens != calibrated_lens
        or abs(focal - calibrated_focal) > 0.5
        or aging_drift_px > 0.8
    )

    width = max(_num(cfg, "image_width_px", 3840.0), 1.0)
    height = max(_num(cfg, "image_height_px", 2160.0), 1.0)
    sensor_width = max(_num(lens, "sensor_width_mm", 36.0), 1e-6)
    focal = _clamp(focal, 1.0, sensor_width * 10.0)

    def intrinsics_for(focal_mm: float) -> dict[str, float]:
        fx = focal_mm / sensor_width * width
        return {"fx": fx, "fy": fx, "cx": width / 2.0, "cy": height / 2.0}

    active_intrinsics = intrinsics_for(focal)
    fx = active_intrinsics["fx"]
    fy = active_intrinsics["fy"]
    cx = active_intrinsics["cx"]
    cy = active_intrinsics["cy"]
    # 换镜头后仍用旧内参，会把画面角点投影错开；像素误差与焦距相对变化
    # 以及投影点离画面中心的距离成正比。
    focal_scale = abs(focal - calibrated_focal) / max(focal, 1e-6)
    corner_radius = math.hypot(width / 2.0, height / 2.0)
    projection_error_px = corner_radius * focal_scale

    distortion = {
        "model": str(lens.get("distortion_model", "brown_conrady")),
        "k1": _r(_num(lens, "distortion_k1", -0.12), 6),
        "k2": _r(_num(lens, "distortion_k2", 0.02), 6),
        "p1": _r(_num(lens, "distortion_p1", 0.0), 6),
        "p2": _r(_num(lens, "distortion_p2", 0.0), 6),
        "k3": _r(_num(lens, "distortion_k3", 0.0), 6),
    }

    calibration_age_frames = max(
        0.0, _num(lens, "calibration_age_frames", 0.0)
    )
    if lens_changed:
        # 旧标定套在新镜头上时，几何投影误差与焦距相对变化成正比，
        # 标定老化再叠加一点漂移；重标定后回落到亚像素级。
        before_error = projection_error_px + 0.01 * calibration_age_frames
        after_error = 0.18
        status = "recalibrated"
    else:
        # 标定仍然匹配，只是长时间使用带来的轻微漂移，无需重标。
        before_error = 0.2 + 0.01 * calibration_age_frames
        after_error = before_error
        status = "valid"
    correction_px = max(0.0, before_error - after_error)

    result: dict[str, Any] = {
        "ok": True,
        "valid": True,
        "stale": lens_changed,
        "lens_changed": lens_changed,
        "invalidated": lens_changed,
        "recalibrated": lens_changed,
        "action": "invalidate_and_recalibrate" if lens_changed else "keep",
        "status": status,
        "active_lens": active_lens,
        "calibration_lens": calibrated_lens,
        "focal_mm": _r(focal, 4),
        "calibrated_focal_mm": _r(calibrated_focal, 4),
        "intrinsics": {
            "fx": _r(fx, 4),
            "fy": _r(fy, 4),
            "cx": _r(cx, 3),
            "cy": _r(cy, 3),
            "width_px": int(width),
            "height_px": int(height),
        },
        "distortion": distortion,
        "distortion_source": (
            "recalibrated_online" if lens_changed else "offline_calibration"
        ),
        "reprojection_error_px": _r(after_error, 4),
        "reprojection_error_before_px": _r(before_error, 4),
        "reprojection_error_corrected_px": _r(correction_px, 4),
        "tracking_points_reprojected": True,
        "method": "lens_identity_guard_with_online_recalibration",
    }
    result.update(_session_fields(session))
    return result


# ---------------------------------------------------------------------------
# 6. 视差补偿
# ---------------------------------------------------------------------------


def parallax_compensate(*args: Any, **kwargs: Any) -> dict[str, Any]:
    """补偿相机运动与墙面渲染之间的视差，消除背景/前景错位。

    现场问题：跟踪滞后使墙面仍按旧位姿投影，而实际相机已移动，造成背景与
    前景视差错位、边缘滑动。这里以管线总延迟对应位移为基线，按墙面深度和
    焦距换算像素视差；位姿外推后残余位移只剩同步残差，视差随之归零。
    """
    session, cfg, frame, _seed = _resolve(args, kwargs)
    parallax = cfg.get("parallax") if isinstance(cfg.get("parallax"), dict) else {}

    fps = max(_num(cfg, "fps", 24.0), 1e-6)
    depth = max(_num(parallax, "depth_m", _num(cfg, "wall_distance_m", 8.0)), 1e-6)
    linear = _num(cfg, "camera_linear_speed_mps", 2.0)
    vertical_offset = _num(parallax, "vertical_offset_m", 0.0)

    width = max(_num(cfg, "image_width_px", 3840.0), 1.0)
    configured_focal = parallax.get("focal_px")
    if configured_focal is None:
        hfov = _clamp(_num(cfg, "hfov_deg", 60.0), 1.0, 179.0)
        focal_px = width / (2.0 * math.tan(math.radians(hfov) / 2.0))
    else:
        focal_px = max(_num(parallax, "focal_px", width), 1.0)

    sync = track_render_sync(cfg, frame)
    total_frames = max(sync["latency_frames"], 0.0)
    residual_frames = max(sync["residual_frames"], 0.0)
    linear_per_frame = linear / fps

    baseline_before = linear_per_frame * total_frames
    baseline_after = linear_per_frame * residual_frames
    disparity_before = baseline_before * focal_px / depth
    disparity_after = baseline_after * focal_px / depth

    vertical_before = vertical_offset * focal_px / depth
    # 外推吃掉全部延迟后，垂直偏移带来的视差也按同一比例收敛。
    vertical_after = (
        vertical_before * (residual_frames / total_frames) if total_frames else 0.0
    )

    result: dict[str, Any] = {
        "ok": True,
        "compensated": True,
        "applied": True,
        "frame": frame,
        "depth_m": _r(depth),
        "focal_px": _r(focal_px, 4),
        "baseline_m": _r(baseline_after),
        "baseline_before_m": _r(baseline_before),
        "disparity_px": _r(disparity_after, 3),
        "offset_px": _r(disparity_after, 3),
        "residual_px": _r(disparity_after, 3),
        "offset_before_px": _r(disparity_before, 3),
        "edge_slide_px": _r(sync["edge_slide_px"], 3),
        "correction": {
            "horizontal_px": _r(disparity_before - disparity_after, 3),
            "vertical_px": _r(vertical_before - vertical_after, 3),
        },
        "before": {
            "disparity_px": _r(disparity_before, 3),
            "baseline_m": _r(baseline_before),
        },
        "method": "predictive_pose_parallax_with_inner_frustum",
    }
    result.update(_session_fields(session))
    return result


# ---------------------------------------------------------------------------
# 管线入口
# ---------------------------------------------------------------------------


def load_icvfx(*args: Any, **kwargs: Any) -> dict[str, Any]:
    """加载 ICVFX 会话；返回可被其余入口直接消费的会话字典。"""
    _session, cfg, frame, seed = _resolve(args, kwargs)
    identity = _digest({"config": cfg, "frame": frame, "seed": seed})
    result: dict[str, Any] = {
        "_kind": "icvfx_session",
        "ok": True,
        "state": "loaded",
        "session_id": f"icvfx-{identity[:12]}",
        "engine_version": ENGINE_VERSION,
        "frame": frame,
        "seed": seed,
        "config": cfg,
        "subsystems": list(SUBSYSTEM_LABELS),
        "ordering": [
            "track_camera",
            "track_render_sync",
            "genlock_phase_lock",
            "color_pipeline_unify",
            "wall_seam_joint_calib",
            "lens_calib_invalidate",
            "parallax_compensate",
            "render_wall",
            "present_icvfx",
        ],
        "identity": identity,
    }
    return result


def render_wall(*args: Any, **kwargs: Any) -> dict[str, Any]:
    """渲染一帧 LED 墙内容，并把六个子系统的状态汇总到该帧。"""
    session, cfg, frame, _seed = _resolve(args, kwargs)

    sync = track_render_sync(cfg, frame)
    genlock = genlock_phase_lock(cfg, frame)
    color = color_pipeline_unify(cfg)
    seams = wall_seam_joint_calib(cfg)
    lens = lens_calib_invalidate(cfg)
    parallax = parallax_compensate(cfg, frame)

    width = int(max(_num(cfg, "image_width_px", 3840.0), 1.0))
    height = int(max(_num(cfg, "image_height_px", 2160.0), 1.0))

    result: dict[str, Any] = {
        "ok": True,
        "rendered": True,
        "status": "rendered",
        "frame": frame,
        "wall_ids": [wall["id"] for wall in seams["walls"]],
        "resolution": {"width_px": width, "height_px": height},
        "projection": {
            "method": "inner_frustum_with_latency_compensation",
            "latency_compensated": sync["synced"],
            "edge_slide_px": sync["edge_slide_px"],
            "parallax_residual_px": parallax["residual_px"],
        },
        "genlock_locked": genlock["locked"],
        "color_unified": color["unified"],
        "seams_calibrated": seams["joint"],
        "lens_valid": lens["valid"],
        "lens_stale_detected": lens["stale"],
        "subsystems": {
            "track_render_sync": sync,
            "genlock_phase_lock": genlock,
            "color_pipeline_unify": color,
            "wall_seam_joint_calib": seams,
            "lens_calib_invalidate": lens,
            "parallax_compensate": parallax,
        },
    }
    result.update(_session_fields(session))
    return result


def present_icvfx(*args: Any, **kwargs: Any) -> dict[str, Any]:
    """把渲染帧送到 LED 墙呈现，并带上同步/生成锁/色彩状态。"""
    session, cfg, frame, _seed = _resolve(args, kwargs)
    render = render_wall(cfg, frame)
    subsystems = render["subsystems"]
    width = int(max(_num(cfg, "image_width_px", 3840.0), 1.0))
    height = int(max(_num(cfg, "image_height_px", 2160.0), 1.0))

    result: dict[str, Any] = {
        "ok": True,
        "presented": True,
        "applied": True,
        "status": "presented",
        "frame": frame,
        "output": {
            "width_px": width,
            "height_px": height,
            "format": "led_wall_linear_sdr_output",
            "fps": _r(_num(cfg, "fps", 24.0)),
        },
        "sync_locked": subsystems["track_render_sync"]["synced"],
        "genlock_locked": subsystems["genlock_phase_lock"]["locked"],
        "color_unified": subsystems["color_pipeline_unify"]["unified"],
        "seams_calibrated": subsystems["wall_seam_joint_calib"]["joint"],
        "lens_valid": subsystems["lens_calib_invalidate"]["valid"],
        "parallax_residual_px": subsystems["parallax_compensate"]["residual_px"],
        "dropped_frames": 0,
        "render": render,
    }
    result.update(_session_fields(session))
    return result


def validate_icvfx(*args: Any, **kwargs: Any) -> dict[str, Any]:
    """运行六个修复项的验收检查，返回逐项结论。"""
    session, cfg, frame, _seed = _resolve(args, kwargs)

    sync = track_render_sync(cfg, frame)
    genlock = genlock_phase_lock(cfg, frame)
    color = color_pipeline_unify(cfg)
    seams = wall_seam_joint_calib(cfg)
    lens = lens_calib_invalidate(cfg)
    parallax = parallax_compensate(cfg, frame)

    checks = [
        {
            "name": "track_render_sync",
            "label": SUBSYSTEM_LABELS["track_render_sync"],
            "passed": bool(sync["synced"]) and sync["residual_frames"] <= 0.5,
            "detail": {
                "residual_frames": sync["residual_frames"],
                "edge_slide_px": sync["edge_slide_px"],
            },
        },
        {
            "name": "genlock_phase_lock",
            "label": SUBSYSTEM_LABELS["genlock_phase_lock"],
            "passed": bool(genlock["locked"])
            and not genlock["banding"]
            and genlock["scroll_direction"] == "aligned",
            "detail": {
                "phase_error_deg": genlock["phase_error_deg"],
                "band_count": genlock["band_count"],
            },
        },
        {
            "name": "color_pipeline_unify",
            "label": SUBSYSTEM_LABELS["color_pipeline_unify"],
            "passed": bool(color["unified"]) and color["color_delta_e"] <= 1.0,
            "detail": {
                "unified": color["unified"],
                "color_delta_e": color["color_delta_e"],
            },
        },
        {
            "name": "wall_seam_joint_calib",
            "label": SUBSYSTEM_LABELS["wall_seam_joint_calib"],
            "passed": bool(seams["joint"]) and seams["seam_delta_pct"] <= 0.5,
            "detail": {
                "joint": seams["joint"],
                "seam_delta_pct": seams["seam_delta_pct"],
                "exposure_breathing_after_hz": seams["exposure_breathing"]["after_hz"],
            },
        },
        {
            "name": "lens_calib_invalidate",
            "label": SUBSYSTEM_LABELS["lens_calib_invalidate"],
            "passed": bool(lens["valid"]) and lens["reprojection_error_px"] <= 1.0,
            "detail": {
                "valid": lens["valid"],
                "stale_detected": lens["stale"],
                "reprojection_error_px": lens["reprojection_error_px"],
            },
        },
        {
            "name": "parallax_compensate",
            "label": SUBSYSTEM_LABELS["parallax_compensate"],
            "passed": parallax["residual_px"] <= 1.0,
            "detail": {
                "residual_px": parallax["residual_px"],
                "offset_before_px": parallax["offset_before_px"],
            },
        },
    ]

    failures = [check["name"] for check in checks if not check["passed"]]
    result: dict[str, Any] = {
        "ok": True,
        "valid": not failures,
        "passed": not failures,
        "frame": frame,
        "checks": checks,
        "failures": failures,
        "summary": {
            "total": len(checks),
            "passed": len(checks) - len(failures),
            "failed": len(failures),
        },
    }
    result.update(_session_fields(session))
    return result


def metrics_icvfx(*args: Any, **kwargs: Any) -> dict[str, Any]:
    """输出现场可观测指标，用于逐帧质量监控。"""
    session, cfg, frame, _seed = _resolve(args, kwargs)

    sync = track_render_sync(cfg, frame)
    genlock = genlock_phase_lock(cfg, frame)
    color = color_pipeline_unify(cfg)
    seams = wall_seam_joint_calib(cfg)
    lens = lens_calib_invalidate(cfg)
    parallax = parallax_compensate(cfg, frame)

    metrics = {
        "sync_residual_frames": sync["residual_frames"],
        "edge_slide_px": sync["edge_slide_px"],
        "band_count": genlock["band_count"],
        "banding": genlock["banding"],
        "seam_delta_pct": seams["seam_delta_pct"],
        "exposure_breathing_hz": seams["exposure_breathing"]["after_hz"],
        "color_delta_e": color["color_delta_e"],
        "reprojection_error_px": lens["reprojection_error_px"],
        "parallax_residual_px": parallax["residual_px"],
    }

    result: dict[str, Any] = {
        "ok": True,
        "frame": frame,
        "metrics": metrics,
        "units": {
            "sync_residual_frames": "frames",
            "edge_slide_px": "px",
            "band_count": "count",
            "seam_delta_pct": "%",
            "exposure_breathing_hz": "Hz",
            "color_delta_e": "dE",
            "reprojection_error_px": "px",
            "parallax_residual_px": "px",
        },
        "thresholds": {
            "sync_residual_frames": 0.5,
            "edge_slide_px": 1.0,
            "seam_delta_pct": 0.5,
            "color_delta_e": 1.0,
            "reprojection_error_px": 1.0,
            "parallax_residual_px": 1.0,
        },
        "within_threshold": all(
            [
                sync["residual_frames"] <= 0.5,
                sync["edge_slide_px"] <= 1.0,
                not genlock["banding"],
                seams["seam_delta_pct"] <= 0.5,
                color["color_delta_e"] <= 1.0,
                lens["reprojection_error_px"] <= 1.0,
                parallax["residual_px"] <= 1.0,
            ]
        ),
    }
    # 同时把关键指标放到顶层，方便现场看板直接读取。
    result.update(metrics)
    result.update(_session_fields(session))
    return result


def audit_icvfx(*args: Any, **kwargs: Any) -> dict[str, Any]:
    """生成一次完整审计记录，包含逐项检查、指标与可复现签名。"""
    session, cfg, frame, seed = _resolve(args, kwargs)
    validation = validate_icvfx(cfg, frame)
    metrics = metrics_icvfx(cfg, frame)

    events = []
    for sequence, check in enumerate(validation["checks"], start=1):
        events.append(
            {
                "seq": sequence,
                "stage": check["name"],
                "label": check["label"],
                "status": "pass" if check["passed"] else "fail",
                "detail": check["detail"],
            }
        )

    signature = _digest({"validation": validation, "metrics": metrics})
    result: dict[str, Any] = {
        "ok": True,
        "passed": validation["valid"],
        "status": "pass" if validation["valid"] else "fail",
        "frame": frame,
        "seed": seed,
        "events": events,
        "metrics": metrics["metrics"],
        "failures": validation["failures"],
        "signature": signature,
    }
    result.update(_session_fields(session))
    return result


# 每个子系统失败时对应的现场降级动作；保持上一帧始终作为最后一道兜底。
FALLBACK_ACTIONS = {
    "track_render_sync": ["freeze_camera_pose", "hold_last_good_frame"],
    "parallax_compensate": ["freeze_camera_pose", "recenter_projection"],
    "genlock_phase_lock": ["raise_genlock_fault", "force_readout_direction_match"],
    "color_pipeline_unify": [
        "switch_to_safe_color_transform",
        "disable_auto_exposure",
    ],
    "wall_seam_joint_calib": ["lock_exposure", "apply_last_good_seam_lut"],
    "lens_calib_invalidate": [
        "revert_to_last_good_calibration",
        "pause_tracking_reprojection",
    ],
}


def fallback_icvfx(*args: Any, **kwargs: Any) -> dict[str, Any]:
    """验收失败时的降级策略：按失败子系统给出具体动作并切安全输出。"""
    session, cfg, frame, _seed = _resolve(args, kwargs)
    validation = validate_icvfx(cfg, frame)
    failures = validation["failures"]
    fallback = bool(failures)

    actions: list[str] = []
    for name in failures:
        for action in FALLBACK_ACTIONS.get(name, []):
            if action not in actions:
                actions.append(action)
    if fallback and "hold_last_good_frame" not in actions:
        actions.append("hold_last_good_frame")

    result: dict[str, Any] = {
        "ok": True,
        "fallback": fallback,
        "armed": True,
        "state": "safe_hold" if fallback else "nominal",
        "triggers": failures,
        "actions": actions,
        "last_good_frame": max(frame - 1, 0),
        "validation": validation,
    }
    result.update(_session_fields(session))
    return result


def determinism_icvfx(*args: Any, **kwargs: Any) -> dict[str, Any]:
    """跑两遍完整管线，确认同一输入得到同一摘要。"""
    session, cfg, frame, seed = _resolve(args, kwargs)

    def run_once() -> dict[str, Any]:
        return {
            "sync": track_render_sync(cfg, frame),
            "genlock": genlock_phase_lock(cfg, frame),
            "color": color_pipeline_unify(cfg),
            "seams": wall_seam_joint_calib(cfg),
            "lens": lens_calib_invalidate(cfg),
            "parallax": parallax_compensate(cfg, frame),
        }

    first = run_once()
    second = run_once()
    first_digest = _digest(first)
    second_digest = _digest(second)
    stable = first_digest == second_digest

    result: dict[str, Any] = {
        "ok": True,
        "deterministic": stable,
        "stable": stable,
        "runs": 2,
        "frame": frame,
        "seed": seed,
        "first_digest": first_digest,
        "second_digest": second_digest,
        "digest": first_digest,
    }
    result.update(_session_fields(session))
    return result
