# docs/ — 开发手册

> **定位**：本目录是 YLR1D 的**开发手册库**。\
> **文档关系**：根 README（门面：简介 / 架构总览 / 快速开始 / 规模质量 / 文档导航）→ 本索引 → 各手册 → 各包 README（`src/<包>/README.md`，功能细节与扩展指南）。[CLAUDE.md](../CLAUDE.md) 为开发备忘（陷阱 / 约定），与手册并列。

## 手册一览

| 手册 | 内容 | 什么时候看 |
|------|------|-----------|
| [architecture.md](architecture.md) | 架构设计详解：总体架构、架构图、数据流、包一览、分层详解 | 想理解系统如何运转 |
| [api-reference.md](api-reference.md) | 全局关键接口速查表 | 对接 / 调试 / 查话题与 action |
| [development.md](development.md) | 开发方式：扩展性设计（稳定契约 + 扩展方向） | 改代码 / 加功能之前 |
| [demo-guide.md](demo-guide.md) | 5 个演示脚本与预期效果 | 展示 / 验收 / 演示前 |

## 维护规则

1. **新增手册**放本目录（kebab-case 英文命名，如 `api-reference.md`）；每份手册头部写「定位 / 读者 / 入口关系」三段（见现有手册格式）。
2. **插图**放 `docs/images/`（本目录引用用 `images/xxx.png`，根 README 用 `docs/images/xxx.png`），命名 kebab-case。
3. **文档与代码同步**：改代码 / 接口 / 启动方式后，同步更新相关手册、根 README、CLAUDE.md 与对应包 README，并检查相互引用（超链接）。
4. **历史 / 过程 / 审查文档不在此目录**：设计稿、方案、实施记录、审查报告（analysis_*）、问题活日志存放在 `notes/`（**私人存档，已 gitignore，不提交**），仅供本机查阅。
5. **各包 README 是权威细节**：手册只做跨包/全局视角的归纳，具体接口参数、launch 用法、开发步骤以各包 README 为准。