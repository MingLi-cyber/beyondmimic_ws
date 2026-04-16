# PM01 Native SDK Vendor Snapshot

This directory is a vendored snapshot of the local PM01 Native SDK, copied from:

`/home/dex/sdk/pm01_native_sdk`

RoboJuDo uses this in-repo copy as the local source of truth for:

- PM01 SDK assets
- PM01 SDK YAML configuration
- PM01 SDK source layout and task definitions

The copy intentionally excludes:

- `.git`
- `build/`
- generated Docker runtime state under `docker/dockers/`
- unrelated `t800` robot assets

If the external SDK is updated, re-sync this directory from the installed SDK before updating PM01 integration code.
