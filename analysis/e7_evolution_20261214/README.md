# E7 运行记录

以 PROTOCOL.json 和 PRESTART_ADDENDUM.json 为准。后者记录实际跨机预演和五种初态哈希，纠正安全校准资料中仰卧初态的手录值。历史仰卧、俯卧和侧卧用原 N3 一次观测作为比较基准。两个留出没有 N3 配对，不据此称新增或丢失。

运行根为两台机器的 atest/oce-e7-20261214。lihe 的 status.json、evidence/<chain>/chain-result.json 和 sysu 的 evaluations、reuse、frozen、platform/runs 保存不同单位。audit_e7.py 只读已封闭的轨迹，写入 sysu 运行根的 safety_v2.json。--reference 重算三次校准档案，不再次运行控制器。原 v4 审计不覆盖。原始运行目录的配置和凭据不随研究脚本提交。
