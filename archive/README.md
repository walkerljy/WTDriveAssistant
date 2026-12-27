# 归档索引

2026-12-27 整理。归档启动脚本仍从项目根目录执行。只有索引与 `launchers/` 进入源码版本库，其余为这台电脑上的本地文件。

| 位置 | 内容 |
| --- | --- |
| [launchers/](launchers/) | 原联合 QuickTurn、记录器、试飞、五边、工作台及旧航线入口 |
| `legacy-src/` | 已归档的 29 份 main 历史源码 |
| `releases/` | 旧单文件 EXE 和对应配置副本、原 build 及 dist 目录 |
| `reports/terrain/` | 丹麦截图分析、大峡谷高程与离线 3D 图 |
| `reports/validation/` | QuickTurn 对照结果、机场海拔对照与 8111 问题记录 |
| `media/` | 图像、演示文稿、旧图标等资料 |
| `local/` | 重放中间缓存 |

原路径、新路径和移动前单文件校验值见本地 `backups/layout-20261227.json`。启动脚本和打包配置已修正相对路径，原始版本可从 `before-layout-20261227` 标签取回。其余本地文件可按清单还原，遇到同名文件先比较，不要直接覆盖。
