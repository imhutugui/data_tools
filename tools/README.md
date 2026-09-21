# tools — 数据验证工具

非自动化测试，是数据分析/验证用的独立工具：

| 文件 | 用途 |
|---|---|
| `test_conversion.py` | 从 MCAP 读 PointCloud2，CDR 解析后存 PCD，并与项目 proto 转换器对比。用法：`python3 tools/test_conversion.py --max-files N` |
| `validate_conversion.py` | 原始 CDR 二进制与 PCD ASCII 输出逐点对比，检查精度损失。⚠️ 内含写死的 macOS 路径（`/Users/wenbow/...`），本机使用前需修改 |

原位于仓库根目录（2026-09-19 整理时移入，名字带 `test_` 但不是自动化测试）。
