# G4.4 Static-P0 vs. Hybrid-P0

本目录归档原版 AWS Small House 的 20 对、40 回合仿真验证。运行编号为 `20261206_232156.uWayuo`，实验基于论文冻结提交 [`c9f6cfd`](https://github.com/kaiyintj/DOG/commit/c9f6cfd45cc680192e779239f7055e06709f86f5)。两臂按类别、起点与种子配对交错运行。Hybrid 先原地复核，首次感知判定为 `NO_EVIDENCE` 时尝试一次可达的路径视点。

## 阅读与复核

| 文件 | 内容 |
| --- | --- |
| [运行报告](REPORT.md) | 原始汇总、分组结果、主动换视点案例和历史对照 |
| [逐回合明细](paired_episodes.csv) · [机器可读汇总](summary.json) | 40 回合配对结果与指标 |
| [离线预筛](OFFLINE_G34.md) · [预筛 CSV](offline_g34_prescreen.csv) | 冻结 G3.4 数据的判定转移及按距离、截断分层的计数 |
| [排程](config/schedule.csv) · [历史逐回合对照](historical_comparison.csv) | 配对条件、配置、评分合同与冻结 Static 参照 |

报告分别列出指定合同和 G4.2-3a(r2) 归档合同的结果。与历史 Static-P0 对照使用归档合同口径。原始仿真帧、完整轨迹、评测与接触日志由本机实验目录保管。
