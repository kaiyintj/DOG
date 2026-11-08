---
title: "EvidMTL: Evidential Multi-Task Learning for Uncertainty-Aware Semantic Surface Mapping from Monocular RGB Images"
authors: "Menon, R.; Dengler, N.; Pan, S.; et al."
year: 2025
journal: "IEEE/RSJ International Conference on Intelligent Robots and Systems"
doi: "10.48550/arXiv.2503.04441"
classification: "A_核心主线"
tags: [证据融合, 深度可靠度, 视角折扣, 语义表面]
date_read: 2026-11-02
---

## 核心主张

论文实验证据：用 evidential 深度/语义预测支持三维融合。[核查原文 v3](https://arxiv.org/html/2503.04441v3)，重点 III-B、IV-B；IROS 2025 身份由[作者履历](https://rohit-menon.com/cv.pdf)补充核对。

## 方法

体素维护 Dirichlet 状态；融合考虑深度不确定性，并给相似视角折扣。完整方案需要专门训练的预测头。

## 关键发现

表 III：ScanNetV2 零样本表面建图，Kimera+SwinMTL 的 3D mIoU 为 0.22，完整方案为 0.29；同时更换前端和融合，不是纯融合消融。直接把普通 logits/one-hot 转证据的变体仅为 0.02/0.01。

## 批判

表 III 未单独给出视角折扣收益；不能据此承诺当前视角限额有效。原文表与正文个别准确率数值有出入，此处以表为准。

## Connection to Research

本项目推断：这是与“质量+多帧有界支持”最贴近的补充之一；支持将几何可靠度、类别分布和重复支持分开检查。现有 SegFormer softmax 不能当作原文 evidential 输出。

## 下一步

先阅读 III-B3/B4 和表 III，定位当前缓存中重复支持是否持续强化同一错误；不把作者整套系统增益归给单个权重。
