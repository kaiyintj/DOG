# G3.6 执行指令：非感知失败不拉黑、多数帧规则、正式闭环重启（2026-11-17）

分支沿用 `g3-verify`，以 G3.5 B 运行代码为基础。只做本文列出的核对，不做额外的测试和防御性加固。README 只记录数据，不写结论。

## 0. 停止 G3.5 B

- 停止 `20261116_G3.5_正式闭环` 批次。正在运行的回合直接中止，不评分。
- 已入账的回合保留在原目录，不并入新批次。在该目录 README 的开头注明："按 G3.6 指令于某时刻停止，已入账 N 条"。

## 1. 代码修改（只改 `task_manager.py`）

### 1.1 验证前转身

`VERIFY_MOVE` 中，在到位后转向实例质心之前，先计算当前偏航与"朝向质心方向"的夹角。夹角 ≤25° 时不转身，直接进入 `VERIFY_LOOK`。超过 25° 才按现有的 `spin_step` 转身。对 `static`、`near` 都生效。

### 1.2 非感知失败不消耗视点、不拉黑

以下验证结果属于**非感知失败**：`spin_aborted`、`move_failed`、`verification_move_timeout`、`no_viewpoint`。

- 发生非感知失败时：
  - 不计入该实例的视点数；
  - 不调用 `reject_instance`；
  - 把这个实例放进"冷却"状态，记录当时机器人的位置，然后回到 `CHECK`，并允许继续探索。
- 处于冷却状态的实例，在机器人离记录位置 ≥1.0 m 之后，才能再次被 `CHECK` 选中。
- 同一实例的非感知失败累计达到 3 次后，调用 `reject_instance('verification_unreachable')`。
- `static` 第二视点没有可选位置时（当前代码返回 `no_viewpoint`），按非感知失败处理。
- 感知层面的 `NO_EVIDENCE`（6 帧都没有可判定的帧）和 `REJECT` 照旧计入视点数，规则不变。
- 每次进入冷却、解除冷却、因累计失败而拉黑，都要写入 `/ovn/status`。
- 240 仿真秒探索预算和 300 仿真秒查询预算都不变。冷却期间照常探索。

### 1.3 视点判定规则

视点判定改为：6 帧中 **≥4 帧** ACCEPT，判视点 ACCEPT；否则只要有 REJECT 帧，就判 REJECT；其余判 NO_EVIDENCE。这与 G3.4 B 和 G3.5 C 的 `majority` 规则完全一致。τ=0.5、θ=−0.10、帧判定和中心点匹配规则都不变。

### 1.4 记录

把 1.1–1.3 的修改写入 `code.diff`。`verifications.csv` 增加以下列：`turn_skipped`；`failure_class`，取值为 `perceptual`、`non_perceptual` 或空；`cooldown_count`；以及每帧的帧判定 `frame_verdict_1..6`。

## 2. G3.5 已入账回合的离线重放（不跑仿真）

对 G3.5 B 已入账回合中所有有 6 帧记录的视点，用多数帧规则重算视点判定。输出 `replay_g35.csv`，列为：`case_id, instance_id, nearest_gt_instance, nearest_gt_class, old_verdict, majority_verdict, frame_verdicts`。只记录数据。

## 3. 冒烟

用第 1 步修改后的代码，跑以下 4 条：

| 起点 | 臂 | 种子 |
|---|---|---|
| `rule_start_3` | `static` | 7 |
| `rule_start_3` | `near` | 7 |
| `table_rule_start_3` | `static` | 7 |
| `table_rule_start_1` | `static` | 7 |

- 报告每条的终态，以及每次验证的 `detail`、`failure_class`、`turn_skipped`，还有冷却和解除冷却的事件。
- 冒烟只用于修程序错误，不调整任何数值。

## 4. 正式闭环

- 矩阵、运行顺序、基础设施失败的重跑规则、原场景跑完后的门槛、评分与输出格式，都与 G3.5 B 相同：原场景 60 条加 v4/v5/v6 共 108 条，臂为 `none`、`near`、`static`。
- `none` 臂也用新代码重跑。第 1 步的修改只影响验证状态，`none` 的行为应当不变。
- 输出目录：`indoor_benchmark_runs/aws_small_house/20261117_G3.6_正式闭环/`

## 总输出

| 内容 | 位置 |
|---|---|
| `code.diff`、冒烟 | `20261117_G3.6_正式闭环/` 下的 `code.diff` 和 `smoke/` |
| 离线重放 | `20261117_G3.6_正式闭环/replay_g35.csv` |
| 正式闭环 | `20261117_G3.6_正式闭环/runs/`、`scores/`、`README.md` |
