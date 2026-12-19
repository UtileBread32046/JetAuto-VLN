# Version Rules / 版本规则

## Canonical version / 规范版本来源

The canonical project version is stored in `VERSION`. New formal releases use the three-part semantic form `vMAJOR.MINOR.PATCH`.

项目规范版本保存在 `VERSION`。新的正式版本必须使用三段式语义版本 `v主版本.次版本.修订版本`。

## Release levels / 版本级别

- **MAJOR** is for incompatible changes or a new major project phase. The user must explicitly authorize the first number.
- **MINOR** is for a complete, useful feature or meaningful capability expansion.
- **PATCH** is for meaningful bug fixes, small adjustments, performance improvements, or polish.

- **MAJOR** 用于不兼容变更或进入重大项目阶段，主版本号必须由用户明确授权。
- **MINOR** 用于完整且有实际价值的新功能或能力扩展。
- **PATCH** 用于有意义的修复、小型调整、性能优化或体验打磨。

## Formal release checklist / 正式发布检查

1. Read this file, `CHANGELOG.md`, Git status, recent history, and existing tags.
2. Keep the release focused and preserve unrelated work.
3. Run relevant checks and report what was and was not checked.
4. Update `VERSION` and add a factual newest entry to `CHANGELOG.md`.
5. Commit the release changes and create a new annotated tag matching `VERSION`.
6. Never overwrite or delete an existing release tag.

1. 读取本文件、`CHANGELOG.md`、Git 状态、近期历史和现有标签。
2. 只纳入本次发布内容，保留无关工作。
3. 执行相关检查，并如实说明已检查和未检查的部分。
4. 更新 `VERSION`，并在 `CHANGELOG.md` 顶部记录真实变更。
5. 提交发布内容，并创建与 `VERSION` 一致的新 annotated tag。
6. 不覆盖或删除已有正式发布标签。

The existing `v1.0` and `v1.5` tags are historical records. The normalized release created by this change is `v1.5.0`.

现有 `v1.0` 和 `v1.5` 标签属于历史记录。本次规范化后的发布版本是 `v1.5.0`。
