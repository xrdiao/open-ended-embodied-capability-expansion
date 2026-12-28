---
name: cap-adapter-elevation-map
description: FastDEM v0.3.1，已对齐米制点云序列到局部高程与占据栅格；保留未知。
---

# 统一能力入口（主控适配）

复用 observed-elevation-mapping 原算法，不改其实现。source ./env.sh 后，从当前工作区运行 bash skills/cap-adapter-elevation-map/prepare.sh；可复用工作区中已固定版本的源码。build_receipt 参数传 work/cap-fastdem-build/receipt.json。输入已按同一重力对齐局部系投影；当前为批量调用，不含实时定位融合。

使用 `./cap describe cap-adapter-elevation-map` 取得签名，通过 `ctx.call("cap-adapter-elevation-map", goal, ...)` 调用。有效返回仅证明声明的组件效果。准入由独立练习证据决定，不等价于完整导航成功。
