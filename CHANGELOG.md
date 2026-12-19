# Changelog

All formal project releases are listed here with the newest release first.

## [v1.5.0] — 2026-12-19

### Added

- Normalized the current runtime release to the semantic version `v1.5.0` without rewriting the historical `v1.5` tag.
- Added `VERSION`, `VERSION_RULES.md`, and this changelog as the project's version-management records.
- Restored the split bilingual `README.md` and `README.zh-CN.md` layout with only small v1.5 runtime notes.
- Preserved the v1.5 runtime hardening, driver isolation, health probes, and legacy watchdog cleanup.

### Validation

- Verified `master` before release and preserved the existing `v1.0` and `v1.5` tags.
- Verified the two README files, version metadata, release documents, and the new annotated tag through the GitHub API.
- Hardware-on-ground navigation, replacement-motor calibration, long-duration USB stability, and full offline-model recovery remain field-validation items.

## [v1.5] — 2026-12-19

Historical two-part release tag retained for compatibility. See `RELEASE_v1.5.md`.

## [v1.0] — 2026-11-30

Geometric navigation backbone milestone. See the original release history and README files.
