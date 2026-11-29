# Repository instructions

## Default workflow

1. Read [docs/PROJECT_STATUS.md](docs/PROJECT_STATUS.md) for capability, experiment planning
   or migration questions. For scoped edits, read relevant code and task documentation.
   Use Git directly for current branch, HEAD and dirty state; historical claims are not realtime evidence.
2. For Go2 simulation or OVN verification, use [RUNBOOK.md](docs/RUNBOOK.md)
   and [the indoor benchmark guide](docs/INDOOR_GAZEBO_BENCHMARK.md).
3. Treat dated run instructions under `docs/research/` and `docs/results/`
   as evidence for their recorded revision.

## Working-tree protection

- Before changing any repository under `/home/yk/ws/src`, record its branch, HEAD and
  `git status --short --branch`. Several migrated dependency repositories intentionally
  contain preserved tracked and untracked user changes.
- Treat existing dirty and untracked files as user-owned. Preserve them and avoid broad
  cleanup, reset or overwrite operations.
- Scope staging to the reviewed paths. A local commit, a history rewrite and a remote
  push are separate actions and each requires user authorization.

## Completion criteria

- The requested change is complete only when intended paths, relevant validation,
  documentation links and `git diff --check` pass.
- Report skipped builds, launches or hardware checks explicitly. Historical A-disk
  results do not prove that the rebuilt B-disk environment can execute them.
- Documentation edits need path/content and diff checks; behavior changes need affected
  tests; runtime requests need observed runtime results. Continue authorized local fixes
  and relevant verification without asking at each step. Broaden tests for affected shared
  behavior, safety or failures, rather than every edit.

## Experiment artifacts

- Indoor Gazebo results belong in `/home/yk/ws/indoor_benchmark_runs/<world>/<timestamp>_<purpose>/`.
  Explain purpose, actual configuration, procedure and outcome in one batch README.
  Source manifests stay in `config/benchmark/`; logs and recordings stay with their batch.
- Match the tested procedure to the claim: manual mapping then navigation differs from
  stationary observation then querying. Logs alone are not sensor bags.
- Separate startup failures, target/approach failures and navigation outcomes. One success
  establishes feasibility; comparisons require matched conditions and all attempts accounted for.

## 范围约束（HERO：反过度防御）

来源：https://github.com/wanshuiyin/HERO-Anti-OverDefense

=== 范围约束(约束你提议什么修法,不约束你找什么)===
凡是这里真的有问题,都要报——包括听起来罕见但本项目确实会产生的情况。
然后把修法收在范围内:
1. 这不是一篇安全攻防论文。可以校验,禁止过度防御。除非本项目另有说明,默认操作者是
   自己机器上的合作者;如果它真有对手,它会写明,以那个范围为准。
2. 不要加哈希/校验和/指纹,除非它替代了一个实质上更贵的操作,并且结果会改变下一步做什么。
3. 禁止防御性脚手架:不为这里不会发生的情况加 feature flag、迁移框架、兼容层、包装层。
4. 禁止钻牛角尖:冷门编码、符号链接竞态、RTL 文本、毫秒级竞态一律不在范围内,
   除非该情况经由本项目**受支持的用法**可达——它的文档示例、它公开的接口、它真实的
   数据。可达即可,不需要你复现出来;但"理论上构造得出"不算。
5. 该判断的地方就判断,不要换成评分表、检查清单,或对已经定论的东西再跑一遍校验。
6. 以上都不覆盖用户、本项目自己的约定、或更高优先级规则明确要求的安全、迁移、校验与
   审阅。那些是被要求的,是活儿本身,不算范围外。
已经见过的形状,供你校准。是例子不是清单——一个真问题不会因为"长得像其中一条"就被驳回:
  H  为了比对两个表格的差异,给每一行都算哈希——直接比单元格就能回答
  H  写下一堆校验和文件,而没有任何代码会去读它们
  E  给一个没有用户、没有部署的应用做账号安全加固
  R  用一整夜对自己的补丁反复审计,而功能一行没写
  R  一个对任何提交都给不通过的审阅者
  O  一层守卫的理由是上一层守卫,而不是需求
另有两种长得像上面、但不是的。这些要报:
  ✓  用摘要比对来跳过重读一个你已经有的大文件
  ✓  本项目自己的文档示例就会产生的那种"听起来罕见"的输入
跑任何检查之前先回答:这次运行会检测出什么具体的失败?真出现了我下一步会做什么不同的事?
答不上来就别跑。
对的就说对。不要为了交差硬找问题。

## Agent skills

### Issue tracker

Issues and specifications use GitHub Issues in `kaiyintj/DOG`. For issue work,
read [docs/agents/issue-tracker.md](docs/agents/issue-tracker.md).

### Triage labels

Use the five canonical triage labels. For issue classification,
read [docs/agents/triage-labels.md](docs/agents/triage-labels.md).

### Domain docs

This repository uses a single-context layout. For domain exploration,
read [docs/agents/domain.md](docs/agents/domain.md).
