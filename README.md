# RM_Drone_Nav

本仓库收录 Linux 仿真、UAV-0 无桨台架记录和早期 C99 主机实验。第一次接手时，先用下面的一组仿真数据复现日志，再看[总体计划](General_Plan.md)中的职责和待确认事项。

| 你想了解什么 | 从哪里开始 | 已有证据 |
|---|---|---|
| 一次仿真运行留下了什么 | [离线回放](#离线回放) | 仓库带有一对 X500 仿真 CSV |
| Linux 仿真做到了哪一步 | [仿真手册](docs/px4_sitl.md#linux-仿真主线) | 2026-11-28 有 PX4 与 Gazebo 的软件在环记录 |
| 实体机已验证什么 | [UAV-0 台架记录](docs/px4_sitl.md#uav-0-无桨台架遥测) | 有线通信和 IMU 有记录，有效 `FlightState` 样本数为 0 |
| 定位是否够用 | [定位判断](General_Plan.md#定位判断) | 实体定位精度、连续性和漂移尚无结论 |
| 新成员需要维护什么 | [职责和范围](General_Plan.md#职责和范围) | 平台、当前工作和历史研究分别列出 |

## 离线回放

在仓库根目录执行。教学样本来自 2026-11-28 的 `linux-default-x500-fixed`。两份 CSV 分别从第一条数据起每十条取一条，并保留末行。在没有飞控、PX4 或 Gazebo 的电脑上也可以阅读。需要 Python 3。图形窗口另需 Tkinter 和桌面环境。

```bash
python3 tools/nav_debug.py --replay \
  --log tests/data/sitl/nav.csv --truth tests/data/sitl/truth.csv
```

按「播放 / 暂停」或拖动时间条。绿线表示估计轨迹，橙线表示仿真器记录的真值轨迹。图中曲线各自减去了起点，不能直接读作绝对位置误差。这里的真值只存在于仿真中。

没有桌面时，用 Python 标准库查看同一对文件。

```bash
python3 - <<'PY'
import csv
from pathlib import Path

for name in ('nav.csv', 'truth.csv'):
    with (Path('tests/data/sitl') / name).open(encoding='utf-8', newline='') as stream:
        rows = list(csv.DictReader(stream))
    print(name, len(rows))
    if name == 'nav.csv':
        print(rows[-1]['stage'], rows[-1]['elapsed_ms'])
PY
```

预期输出如下。

```text
nav.csv 32
done 30573
truth.csv 45
```

两个文件的采样时刻不同。试着解释为什么不能按行号相减，以及为什么这组数据无法证明实体机的定位精度。可在[会话记录](docs/px4_sitl.md#可复核的会话)中核对样本与完整会话的关系。

## 离线构建检查

基础检查只需要 CMake 3.16 及以上版本和 C99 编译器。以下命令验证早期主机回放工具能重复读取固定输入。

```bash
cmake -S . -B build/replay -DCMAKE_BUILD_TYPE=Debug
cmake --build build/replay --target nav_replay
(cd build/replay && ctest -R '^replay_determinism$' --output-on-failure)
```

这里使用的是 [C99 静止样本](tests/data/replay_stationary.csv)。它和上面的 PX4 日志格式不同。测试通过表示相同输入的回放结果一致，不代表完成了新的仿真会话。

## 项目索引

- [总体计划](General_Plan.md)记录分工、平台选择、定位问题和后续工作。
- [Linux 仿真与台架记录](docs/px4_sitl.md)记录各自的环境、结果和限制。软件在环简称 SITL，指在电脑上运行飞控软件和仿真环境。
- [开发流程](docs/development_workflow.md)说明如何保留工程证据和更新文档。
- [架构评审](docs/architecture.md)和[原系统讲解](docs/system_overview_and_presentation_guide.md)保留早期 C99 设计，供查阅旧实验时使用。
