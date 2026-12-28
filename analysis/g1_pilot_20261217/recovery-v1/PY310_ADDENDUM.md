# Python 3.10 兼容性补记

lihe 和 sysu 生产 Python 均为 3.10。最初的 A1-1-r1 与 A2-1 冻结交付已保留。两席原 eval/failure.json 记录的错误发生于遍历候选时，正式 S/H 还未执行。通过分块读取计算同一 SHA-256，修复评测、归档重试和最终验收中的 Python 3.11 专用调用。已失败的正评在 compat-py310 子目录使用原冻结交付、原起点、原运行入口和评分器。原故障回执保留，后续席位使用兼容实现。pre-py310 保留修改前实现；原冻结清单不改。主控回调使用 gpt-6.2-sol low standard，求解席继续 high standard。
