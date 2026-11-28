# pairwise-icvfx-genlock

## 领域

游戏、图形与多媒体

## 主题

LED 虚拟拍摄摄像机内视效同步

## 说明

跟踪与渲染同步、生成锁相位锁定、色彩管线统一。

初始状态下 `graphics/icvfx.py` 中所有函数抛出 `NotImplementedError`，测试全部失败。
修复实现后运行：

```bash
python -m pytest -q
```

期望全部通过。

## 修复内容

`graphics/icvfx.py` 实现了六个耦合问题，默认配置就是现场故障场景：

| 入口 | 现场问题 | 修复做法 |
| --- | --- | --- |
| `track_render_sync` | 快速摇摄时墙面透视慢两帧，背景/前景视差错位 | 跟踪+渲染+显示延迟合并为总延迟，用相机速度外推位姿；残差 > 0.5 帧判失锁 |
| `genlock_phase_lock` | 相位偏移、刷新/快门方向相反，滚动黑带逐帧漂移 | 相位锁到刷新起始沿、读出方向与扫描同向、曝光跨整数刷新周期（微调刷新率 ≤2%） |
| `color_pipeline_unify` | 把 LED 墙当 SDR，相机 Log 不匹配，绿幕溢色 | Rec.709 EOTF 线性化 → ACEScg 工作空间 → LogC3/ACEScct，含去溢色矩阵与 18% 灰锚点 |
| `wall_seam_joint_calib` | 各墙独立校准，接缝亮度跳变、跨接缝曝光呼吸 | 以整墙实测均值联合求解亮度增益与 RGB 色温增益，锁定曝光 |
| `lens_calib_invalidate` | 换镜头后沿用离线标定，跟踪点投到错误墙面 | 镜头 ID/焦距/标定老化即失效旧标定，重算内参与畸变，输出重投影误差 |
| `parallax_compensate` | 跟踪滞后造成视差与边缘滑动 | 以总延迟位移为基线按深度/焦距换算像素视差，外推后残余归零 |

管线入口：`load_icvfx` → `track_camera` / `render_wall` / `present_icvfx`，
验收与观测：`validate_icvfx` / `metrics_icvfx` / `audit_icvfx`（可复现签名）、
`fallback_icvfx`（按失败子系统降级）、`determinism_icvfx`（两次运行摘要一致）。

所有入口接受可选的配置字典或 `load_icvfx()` 返回的会话字典；不传参数时使用内置默认
配置。行为测试在 `tests/test_icvfx_behavior.py`。

