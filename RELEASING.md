# Releasing

## Versioning (semver)

`vMAJOR.MINOR.PATCH`:

- MAJOR: a breaking change to a published interface (CAN frame layout, SDO
  object dictionary, settings/NVS format without migration, wiring contract).
- MINOR: new features, backward compatible (new SDO object, new slave, new
  board target).
- PATCH: bug fixes only.

Still 0.x: minor may carry small breaks, but call them out in CHANGELOG.

## Cutting a release

1. Update CHANGELOG.md: rename `[Unreleased]` to the new version + date, add a
   fresh empty `[Unreleased]`, fix the compare links at the bottom.
2. Commit it.
3. Tag and push:

       git tag v0.2.0
       git push origin v0.2.0

   Or, from the Actions tab, run "Build release firmware" and enter the tag.
4. The release-flasher workflow builds all boards, publishes the GitHub Release
   with factory.bin assets, and triggers the Pages redeploy. The release notes
   are taken from the matching CHANGELOG.md section.

## What ships

Each release carries `polybms-<board>-factory.bin` for t_can485, t_2can,
t_2can_fd, and m5dial: a full image (bootloader + partitions + app) flashable
at offset 0x0, and the source the web flasher at /flasher/ serves.
