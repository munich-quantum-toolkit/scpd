<!-- Entries in each category are sorted by merge time, with the latest PRs appearing first. -->

# Changelog

All notable changes to this project will be documented in this file.

The format is based on a mixture of [Keep a Changelog] and [Common Changelog].
This project adheres to [Semantic Versioning], with the exception that minor
releases may include breaking changes.

## [Unreleased]

### Added

- ✨ Add the pre-feedline refinement as the second phase of the Final stage of
  MQT SCPD. It draws every wire of the ring again toward the middle of the room
  that its neighbors leave, and `06-final.fb` keeps a snapshot of each phase
  ([#209]) ([**@FeldmeierMichael**])
- ✨ Add pre-feedline routing as the Final stage of MQT SCPD. The stage checks
  wire clearance and adds meanders to short resonators. Final plots and layout
  exports use the centerlines in `06-final.fb` up to their grid endpoints
  ([#197]) ([**@FeldmeierMichael**], [**@marcelwa**])

### Changed

- Stage artifacts use the `SCP3` format. Regenerate existing runs from their
  chip and configuration ([#197]) ([**@FeldmeierMichael**], [**@marcelwa**])
- A full run now continues through Final. Set `run.stop_after = "detail"` to
  stop after Detail ([#197]) ([**@FeldmeierMichael**], [**@marcelwa**])

### Fixed

<!-- Version links -->

[unreleased]: https://github.com/munich-quantum-toolkit/scpd

<!-- PR links -->

[#209]: https://github.com/munich-quantum-toolkit/scpd/pull/209
[#197]: https://github.com/munich-quantum-toolkit/scpd/pull/197

<!-- Contributor -->

[**@FeldmeierMichael**]: https://github.com/FeldmeierMichael
[**@marcelwa**]: https://github.com/marcelwa

<!-- General links -->

[Keep a Changelog]: https://keepachangelog.com/en/1.1.0/
[Common Changelog]: https://common-changelog.org
[Semantic Versioning]: https://semver.org/spec/v2.0.0.html
