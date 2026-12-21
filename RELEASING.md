# Releasing trussx

## Release series

The **0.3.x** series uses self-weight by default and makes analysis results
available after a successful solve. Version **0.3.1** uses the framex backend.
Minimum supported Rust: **1.87**.

Preparation is separate from publication. A dry run packages and verifies the
crate without uploading it. This checkout may contain an uncommitted candidate;
successful local checks do not imply a GitHub CI run or a crates.io publication.

## Local verification

Install Rust 1.87 if it is not already available:

```sh
rustup toolchain install 1.87.0 --profile minimal
```

Then run the candidate checks:

```sh
./scripts/check-release.sh --allow-dirty
```

This checks formatting, strict Clippy, tests and doctests on the active toolchain,
all targets on Rust 1.87, rustdoc, and `cargo publish --dry-run`. The script stops
on any failed check and never uploads. Omit `--allow-dirty` for the final clean
release checkout. `cargo package --list --allow-dirty` shows the exact file set.

The `.crate` is generated under `target/package`. It includes the material data,
tests/fixtures, examples, license, and user documentation. Runtime logs, CI files,
and local build assets are excluded. Inspect and checksum the artifact, and smoke
test a consumer against the extracted package rather than only the source tree.

## Publication procedure

Perform these steps only when the release/push/publication actions are authorized:

1. Confirm the candidate version is still unused on crates.io. Review the changelog and migration
   notes, and set the actual release date.
2. Commit the reviewed changes and deliver them to the release branch/main under
   the normal review process. Require GitHub CI to pass for that exact commit.
3. From a clean checkout of that commit, rerun `./scripts/check-release.sh`.
4. Use the existing approved Cargo credential mechanism. Do not paste registry
   tokens into shell history, repository files, logs, or release artifacts.
5. Run `cargo publish --locked`. This is the actual upload and is not part of
   preparation. Do not use `--allow-dirty` for the real upload.
6. Verify crates.io reports the new version, then test a fresh consumer using the registry
   dependency an exact version requirement with no path override. Verify docs.rs separately.
7. Tag the exact published source commit with the matching `vX.Y.Z` tag, push the tag, and publish release
   notes through the authorized GitHub release process. Record registry URLs and
   the published artifact checksum.

There is no automatic publish-on-tag workflow in this repository. Versions on
crates.io cannot be overwritten; a failed post-publication validation requires a
new version or an explicitly authorized yank, not a replacement upload.

## Reference

- [Cargo publishing guide](https://doc.rust-lang.org/cargo/reference/publishing.html)
- [Cargo compatibility guide](https://doc.rust-lang.org/cargo/reference/semver.html)
