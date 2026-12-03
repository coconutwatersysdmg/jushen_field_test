# Final lidar pipeline integration plan

> **For agentic workers:** Execute inline with superpowers:executing-plans; user has authorized direct software integration.

**Goal:** Keep the confirmed point-cloud pipeline self-contained in jushen_field_test, including conditional ±3° head refitting.
**Architecture:** Retain XYZ-only RANSAC routing and separate bundled 3/5-class models. Keep measured-floor height regions and existing rotations; add a local conditional head guard and package the already-reviewed isolated-floor filter used by the batch results.
**Tech Stack:** Python, NumPy, SciPy, Open3D, PyTorch.
**Spec:** User instructions in this chat, 2026-12-03.

## Global constraints
- Original head fit within ±3° stays numerically unchanged; only outside fits use the selected bounded maximum-consensus search.
- Other transverse edges share the selected head direction; longitudinal sides remain parallel.
- Each network group has 98,304 points. RANSAC, not a learned classifier, chooses the model branch.
- Keep -1° post-segmentation truck rotation, WORLD -90.7° yaw and (13939,7715,0) mm translation.
- Height uses each measured label floor, independent of support extension; high label2 length 5%–95%.
- No dependency on Desktop experiment folders or Codex work scripts. Do not delete Desktop files or operate field hardware.

## Review focus
- Exact ±3° boundaries preserve the old fit, including its intercept.
- Sparse points cannot fabricate an admissible direction when no supported line exists.
- Raw exported labels and point ordering survive geometry-copy filtering.
- Both model files and the RANSAC module remain local when the project moves.
- Software service forwards configuration and applies each coordinate rotation once.

## Tasks
- [x] Add focused failing tests for the conditional head guard and local workflow contract.
- [x] Implement head_reference.py and integrate its guard, configuration, and diagnostics.
- [x] Package the reviewed floor isolation filter and wire geometry-only filtering without changing raw exports.
- [x] Verify RANSAC routing, bundled model metadata, service entry, full coverage, and transformations; check 333 cached measured head candidates (332 unchanged, one conditional refit), rerun full geometry/H for the only triggered case, and process one real PCD through each model branch.
- [x] Write a self-contained operating/algorithm guide and manifest inside the software; verify no experiment imports or runtime paths remain.

## Execution ledger
- Existing software already contains board_type_ransac.py, both checkpoints, full-coverage inference, measured-floor heights, and rotations.
- No acquisition or device configuration changes are part of this algorithm integration.

## Verification results
- 10 final-package tests and 7 existing routing/full-coverage tests pass.
- Actual service PCD entry: high-low model 5 classes, 8 corners; single model 3 classes, 4 corners; both complete, CUDA, 98304 points per group.
- 333 stored measured head candidate sets: 332 original lines exactly retained; one -8.799 degree fit refitted to -0.375 degree. Full installed geometry/height for that case succeeds.
- 27 local runtime code/model assets checked; no Desktop experiment imports or runtime paths found in the lidar module/service/config.
- No hardware connection, watcher, Desktop deletion, or software restart performed.
