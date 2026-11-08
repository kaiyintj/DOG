---
title: "Memory-Efficient Real Time Many-Class 3D Metric-Semantic Mapping"
authors: "Nadgir, V.; Marques, J.M.C.; Hauser, K."
year: 2025
journal: "IEEE/RSJ International Conference on Intelligent Robots and Systems"
doi: ""
classification: "C_工程背景"
tags: [多类融合, 内存压缩, 三维校准, 强对照]
date_read: 2026-11-02
---

## 核心主张

论文实验证据：以有限每体素存储近似多类融合。[作者全文](https://motion.cs.illinois.edu/papers/IROS2025-Nadgir-CompressedSemanticMapping.pdf)，核查 III–IV；[作者实现与会议信息](https://github.com/uiuc-iml/memory-efficient-3d-semantic-mapping)。未独立查得出版 DOI，留空。

## 方法

CTKH 维护 top-k 类计数；EF 编码概率后在低维空间融合，再解码。后者需要训练编码器/解码器。

## 关键发现

ScanNet++ 使用 101 类评价；计算效率实验另用 ADE20K SegFormer，不能混作相同配置。BS3D 无语义真值，以直方图融合的高置信结果作伪真值，仅表明一致性。

## 批判

有界内存不同于本项目有界证据强度；不能据此证明浓度限幅。其主要目标为扩展类别规模，七类地图未必需要压缩。

## Connection to Research

本项目推断：数据/模型家族接近，尤其值得借鉴同前端的平均、直方图、贝叶斯融合对照及指标报告。论文绝对精度不可与本地自定义七类直接比较。

## 下一步

优先看 IV-B/D 的前端、标签与评价条件，再看压缩机制；当前无需接入编码网络。
