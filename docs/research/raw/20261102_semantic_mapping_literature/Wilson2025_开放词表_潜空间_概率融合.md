---
title: "LatentBKI: Open-Dictionary Continuous Mapping in Visual-Language Latent Spaces with Quantifiable Uncertainty"
authors: "Wilson, J.; Xu, R.; Sun, Y.; et al."
year: 2025
journal: "IEEE Robotics and Automation Letters"
doi: "10.48550/arXiv.2410.11783"
classification: "D_方法借鉴"
tags: [开放词表, 潜空间, 空间核, 概率地图]
date_read: 2026-11-02
---

## 核心主张

论文实验证据：将 BKI 扩展到神经特征的分布，而非仅融合固定类别概率。[原文 v2](https://arxiv.org/html/2410.11783v2)，核查 III–IV，首页记录 2025 年接受。

## 方法

高斯共轭模型维护特征均值与协方差，核利用邻域。LSeg/CLIP 特征可解码为文本查询；PCA 降维并近似对角协方差。

## 关键发现

表 II 的 MP3D mIoU：VLMap 为 12.53%，LatentBKI k=3 为 14.18%。但表 I 室内对照低于单核 ConvBKI：16.15% 对 16.69%；并非全面精度领先。

## 批判

潜空间方差及其错误排序不能直接等同类别概率校准；推断、存储与现有 Dirichlet 八通道状态不同。

## Connection to Research

本项目推断：适合将来恢复独立 CLIP 对照、扩展开放词表查询。对目前冻结 SegFormer 后验的小幅分类改善，优先级低于前面三篇。

## 下一步

将其作为开放词表分支的文献入口；若以后实施，比较同一特征前端的加权平均与同核概率融合。
