---
name: resync-from-2026
description: Port source changes from the FRC8592/2026-Rebuilt competition repo into this 2027 WPILib port. Use when asked to resync, catch up, pull in, or copy over changes from the 2026 repo / 2026-Rebuilt / robot-production, or when work done upstream needs to land here.
---

# Resyncing from 2026-Rebuilt

## What this repo actually is

`src/` here is a copy of `robot-production/src/` from
[FRC8592/2026-Rebuilt](https://github.com/FRC8592/2026-Rebuilt), produced by the WPILib
"import 2025 project" flow, which rewrites `edu.wpi.first.*` → `org.wpilib.*` using a rename table
that ships inside the vscode-wpilib 2027 alpha `.vsix`.

Upstream is **still the team's active competition repo**, so it keeps moving and this port falls
behind. Resyncing is therefore a recurring job, not a one-time import.

Two consequences shape everything below:

1. **`src/` is expected to be a byte-exact mirror** of upstream run through the rename table. Keep it
   that way. Local fixes make every future resync a merge conflict, and they strand the fix where the
   competition code cannot use it. Fix bugs upstream and port the fix down.
2. **Everything outside `src/`** — `build.gradle`, `gradlew`, `.wpilib/`, `vendordeps/`,
   `.github/workflows/` — belongs to the 2027 template and to this repo. Never port those from 2026.

## The tool

`scripts/port.py` does the mechanical part. `scripts/java_replacements.json` is the importer's rename
table (355 rules), vendored so a resync does not depend on an unzipped `.vsix` lying around.

It assumes upstream is cloned beside this repo as `../2026-Rebuilt`; override with `UPSTREAM_REPO`.
It reads upstream through `git show`, so no upstream checkout or branch switching is needed.

```bash
P=.claude/skills/resync-from-2026/scripts/port.py

python3 $P baseline              # which upstream commit does this repo currently mirror?
python3 $P steps <baseline> origin/main  # first-parent steps from there to upstream main
python3 $P diff <commit> [file…] # what porting that step would change (no writes)
python3 $P apply <commit> [file…]# write renamed upstream content over local files
python3 $P verify <commit>       # assert src/ == normalized upstream at <commit>
```

## Procedure

**1. Find the baseline.** `port.py baseline` searches all upstream commits for the newest one whose
normalized `robot-production/src` tree equals this repo's `src` exactly. Do not trust dates or commit
messages for this — the 2026-11-21 import was actually taken from a three-week-stale working copy
(`1a919dd`), which is the whole reason the first resync was needed.

If `baseline` reports no match, `src/` has local edits. Find them (`port.py verify <best guess>`) and
decide deliberately whether each one goes upstream or gets reverted before continuing.

Fetch upstream first (`git -C ../2026-Rebuilt fetch`) and pass `origin/main` wherever a target is
taken: the sibling clone is a working checkout whose local `main` is often stale. `steps` defaults to `main`.

**2. Enumerate the work.** `port.py steps <baseline>` walks upstream `main` **first-parent**, so each
step is one upstream merge — i.e. one upstream PR, which is one ticket — and lists the files it
touches under `src/`. Replay in that order: steps touch the same files in sequence and later ones
depend on earlier ones.

Read the upstream diff for each step (`git -C ../2026-Rebuilt diff <prev>..<step>`) before porting it.
You need to know what it does to write the commit message and to spot bugs worth reporting.

**3. Port, one step at a time.**

```bash
python3 $P diff <step>     # read it first
python3 $P apply <step>
python3 $P verify <step>   # must print "src/ matches normalized upstream at <step>"
```

`apply` with no file list ports everything that differs at that step, which is what you want when
replaying in order. It **does not delete**: when a step removes a file upstream, `verify` reports it as
"only local". `git rm` it yourself (e.g. `Constants.java` at `#265`, `Intake.java` at `#277`).

**4. Commit one step per commit**, subject `#<original ticket> - <imperative summary>`, where the
ticket is the **upstream** ticket the step came from (`FRC8592/2026-Rebuilt`'s numbers — that is the
team's tracker, see `CONTRIBUTING.md`). Credit the upstream authors:

```bash
git -C ../2026-Rebuilt log --format='%an <%ae>' <prev>..<step> | sort -u
```

…and put each in a `Co-Authored-By:` trailer. The body should say which upstream PR/commit it is, what
it changes, and any upstream bug being carried along deliberately. For upstream commits that went
straight to `main` with no ticket, use the resync ticket's number instead.

**5. One pull request for the whole resync**, not one per upstream ticket. Target `main`, close the
resync ticket with the full cross-repo form (`Closes FRC8592/2026-Rebuilt#<n>`), and list the commits.

**6. Report what you found** on the resync ticket rather than fixing it here — upstream bugs the port
surfaced, importer defects, anything that made the sync harder.

**7. Update the sync point** — the `2347d46`-style references in `CLAUDE.md` and `README.md` — so the
next person knows where this port stands without re-deriving it.

## Verifying, when the build cannot go green

The 2027-alpha vendordeps for Phoenix 6, REVLib, PathPlannerLib, AdvantageKit and PhotonLib do not
exist yet, so `./gradlew build` fails no matter what. Baseline the error count **before** touching
anything and compare after (`javac` stops at 100 errors by default — see `CONTRIBUTING.md` for the
`-Xmaxerrs` init script). What matters is not the number but the **set of error kinds**: it should
stay a subset of "package `<vendor>` does not exist" and its knock-on `cannot find symbol`. Any new
kind of error is a regression in the port.

```bash
diff <(grep -oE 'error: .*' before.log | sort -u) <(grep -oE 'error: .*' after.log | sort -u)
grep -rn 'edu.wpi.first' src/     # must be empty
```

Then say plainly in the PR that the build is red with the known vendordep errors, with the before and
after counts. Do not claim a green build or a simulation run you could not have done.

## Steps that look like work but are not

Upstream changes outside `src/` are usually no-ops here. From the first resync:

| Upstream | Why it is a no-op |
| --- | --- |
| CI workflow (`#169`) | Its workflow runs from `robot-production/` in a roboRIO container. This repo has its own correct workflow. |
| Remove ChoreoLib (`#209`) | Deletes a `vendordeps/` file this repo never had — the importer copies only `CommandsV2.json`. |
| Config generator, added then reverted (`#256`, `#263`) | Net zero in the range. Walking first-parent shows both; port neither. |

Also: `src/main/java/frc/robot/BuildConstants.java` is generated by the `gversion` Gradle plugin and
is gitignored in both repos. It is not part of the mirror, and `port.py` skips it. If it reappears,
something is wrong. `src/main/java/frc/robot/Constants.java` is the same since `#265`: it is generated
from `src/main/deploy/*.conf` by the `generateCode` task and gitignored, and `port.py` skips it too.

### The one build-file exception: `#265`

Upstream `#265` (StormConfig) deleted `Constants.java` and added Gradle tasks to generate it. That wiring
was ported into this repo's `build.gradle` by hand: the `com.typesafe:config` dependency, the `generate`
and `test` source sets, and the `compileGeneratorCode`/`generateCode` tasks, with none of upstream's
roboRIO or gversion lines. It is the only upstream build change ported so far. When a later upstream step
touches that block in `robot-production/build.gradle`, carry the change across the same way. Everything
else in upstream `build.gradle` stays a no-op.

## Known importer gaps

The rename table is good but not complete. These are not yours to fix mid-resync; know them so you do
not misread them as port errors.

- **It emits a duplicate import.** `Scoring.java` and `Swerve.java` get `org.wpilib.driverstation.Alliance`
  twice, because the table maps both `DriverStation` and `DriverStation.Alliance` onto it. Untidy but
  harmless: an identical repeated single-type import is legal Java (JLS 7.5.1), and javac does not flag it.
- **`org.wpilib.vision.apriltag`** (`AprilTagFieldLayout`, `AprilTagFields`) does not exist in
  alpha7; the table renames the import to a package that is not there.
- **`TimedRobot.testInit/testPeriodic/testExit`** became `utilityInit/utilityPeriodic/utilityExit` in
  2027 and the table does not rename overrides.

What it does handle correctly, for the avoidance of doubt: `edu.wpi.first` names inside **string
literals**, which the StormConfig generator depends on (`ConfigTypes` emits import names as
strings); the `DriverStation` split into `org.wpilib.driverstation.*`, `ChassisSpeeds` → `ChassisVelocities`, and `org.wpilib.command2`.
