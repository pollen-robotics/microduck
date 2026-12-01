---
description: Diagnose a microduck report by its ID (MD-XXXXXX), from the reports dataset
argument-hint: MD-XXXXXX
---

Diagnose the microduck report **$ARGUMENTS**.

Reports come from the app's **Get help** and from `duckctl report`, through the drop box Space
`pollen-robotics/microduck-reports`, and are stored in the private dataset of the same name. The
Space's README describes the shape. We are checking whether a diagnosis from a report is good
enough to give people automatically, so be the careful engineer the person would have liked to
reach, and say how sure you are.

## 1. Fetch it

```bash
hf download pollen-robotics/microduck-reports --repo-type dataset --include "reports/*/*-$ARGUMENTS.json" --local-dir /tmp/microduck-reports
```

It needs an `hf auth login` with access to the pollen-robotics org. Read the file it names. If
nothing matches, say so and stop: do not guess at a report.

## 2. Read it like a support engineer

- Start from `user_note`: that is the symptom. The telemetry is evidence for or against an
  explanation of it, not the problem itself. A report that looks healthy does not mean the
  person is wrong — many problems are mechanical or about expectations.
- `robot.health` is the robot's own verdict. Read its fields as `duck-ipc-proto`'s doc comments
  say (`HealthResult` and the types beside it): **absent is not zero**, and **`degraded` means
  the board or hardware, not the release**, so updating or rolling back cannot fix it.
- Read the logs against the code that printed them: grep this repo for a line's text to find
  what it means and what leads to it. `-- … --` lines are the robot's own markers (a restart).
- `robot.policies` says what each slot runs and whether a load failed and fell back; with
  `robot.mode` (walk or roller), it is the first thing to check when the symptom is about how the
  robot moves, before blaming a motor.
- `logs_previous_boot.robotd` is what `robotd` said before the last restart. If the person
  mentions the robot stopping, rebooting or going limp, the cause is more likely there than in
  `logs`, which starts after it.
- `phone` (app reports only) is what the phone saw. When `robot` is empty, the phone could not
  reach the duck and this is the whole report: `seen` null means the sweep never heard it
  (off, flat, out of range, or not booting); `seen` with a `connect_error` means it was there and
  refused, and the error's detail is the radio's own words. `cause` is the app's reading, and it
  has already shown the person that cause's fix (`microduck-app/src/robot/reach.ts`), so say
  whether you agree and what comes after those steps rather than repeating them.
- `errors` lists calls that failed. A failure is a finding too (a daemon down, a robot too old
  for a method).
- Check versions (`greeting`, `services[].identity`, `os_status`) against what the docs and the
  code at `main` assume.

## 3. Write the diagnosis

In exactly this shape, short, written so it could be pasted to the person after a human check:

```markdown
# <ID> — <one-line symptom>

**Most likely cause** (confidence: high | medium | low): …

**Evidence**
- <field path or log line> → what it shows

**What to do** (gentlest first)
1. …

**Other explanations not ruled out**
- …

**What would settle it**
- <a question for the person, or a command to run>

**Missing from the report**
- <data that would have made this certain; this is how the report gets better>
```

Only recommend commands and procedures that exist in `docs/` or in the code. Never suggest
reflashing, opening the robot or editing files on it unless that is the documented fix for this
fault; when the fix needs a part or a human, say so.

## 4. Keep it for comparison

Write the diagnosis to `/tmp/microduck-reports/reviews/$ARGUMENTS.md`, with this front matter
on top for the team to fill in once they know what was really wrong:

```yaml
---
id: <ID>
diagnosed_by: <your model id>
diagnosed_at: <today, ISO date>
actual_cause:            # filled in by the team
diagnosis_was: pending   # right | partly | wrong, filled in by the team
---
```

Then **ask** before uploading it to the dataset, and only on a yes:

```bash
hf upload pollen-robotics/microduck-reports /tmp/microduck-reports/reviews/$ARGUMENTS.md reviews/$ARGUMENTS.md --repo-type dataset --commit-message "Diagnosis of $ARGUMENTS"
```
