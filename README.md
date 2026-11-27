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
