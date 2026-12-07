# Pre-repair Phase 8 recovery

Use the original source checkpoint
`767c1bc7017b0f63368f2046369b724174de0225`. The backup ref is
`backup/pre-phase-3r` and the annotated tag is `pre-phase-3r-verified`.
The backup branch is treated as immutable. GitHub settings remain outside
these instructions.

## Fresh worktree from the local source repository

```zsh
cd ~/jethexa_vm/src/toddler_sim
git worktree add --detach ~/jethexa_vm/phase8-pre-repair backup/pre-phase-3r
git -C ~/jethexa_vm/phase8-pre-repair rev-parse HEAD
```

Use a fresh destination for each restore. To edit the restored source, use
`git checkout -b phase8-recovery-local` from the detached worktree.

## Fresh SSH clone

```zsh
phase8_restore_dir=$(mktemp -d /tmp/phase8-github.XXXXXX)
git clone --branch backup/pre-phase-3r git@github.com:YeabsiraMussie/Autonomous-Toddler-Monitoring.git "$phase8_restore_dir"
git -C "$phase8_restore_dir" rev-parse HEAD 'pre-phase-3r-verified^{commit}'
```

## Restore from the tagged local bundle

```zsh
phase8_backup_dir=~/jethexa_vm/shutdown-checkpoint/pre-phase-3r.Bmfiuh
(cd "$phase8_backup_dir" && sha256sum -c SHA256SUMS.verified)
phase8_restore_dir=$(mktemp -d /tmp/phase8-bundle.XXXXXX)
git clone --branch backup/pre-phase-3r "$phase8_backup_dir/toddler_sim-pre-phase-3r-verified.bundle" "$phase8_restore_dir"
git -C "$phase8_restore_dir" rev-parse HEAD 'pre-phase-3r-verified^{commit}'
```

Both printed hashes should be the checkpoint above. Restore the
manufacturer packages and ROS overlays described in RECOVERY.md before
building. In the recovered workspace, use PHASE8_DEMO.md from the exact
checkout to install the local audio dependencies, build with catkin,
configure ports, and launch HRI. Leave the existing project worktree alone
when testing recovery.
