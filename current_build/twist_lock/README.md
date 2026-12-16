# Twist lock: the Swing can turn but can't lift off (9 Dec 2026)

**Parts:** `../stl/SwingTrack_v2_twistlock.stl` (print part 12) and `../stl/Swing_v4_counterweight_twistlock.stl` (print part 02). They replace `SwingTrack_v1` (now in `old_data/other_designs/superseded_parts/`) and, for printing, `Swing_v3_counterweight_hornlock`. v3 stays in `stl/` because v4 is built from it and the sim model still uses it.

**Demo:** `twist_lock_demo.mp4` (28 s CAD animation: fitting, locking, then the arm working). `twist_lock.png` shows four frames from it.

![](twist_lock.png)

## Why

SwingTrack_v1 stops the Swing tipping down onto the base servo. Nothing except the horn screw stops the opposite side lifting up. The turning group (Swing, counterweight, arm, about 137 g) pivots on the ring edge and pulls up on the horn screw (sim model, 5 g payload):

| Arm | Pull on the horn screw |
| --- | --- |
| Straight out forward | ~80 g |
| Straight up | ~15 g |
| Folded two-thirds over the back | ~340 g |
| Folded all the way over the back | ~390 g |

The whole robot does not tip: its centre of mass stays within 52 mm of the axis, and the wide foot's edge is 90 mm out.

## How it works

| Part | Change |
| --- | --- |
| Track v2 | Same legs and clearances as v1. The top is now a **lip** (r 14–19.5, z 30.0–31.6) over a slimmer band (r 14–17.3). The lip has **4 notches**, at 54–86°, 94–126°, 214–246° and 294–326° (foot frame, +x = front) |
| Swing v4 | Swing_v3 plus **4 hooks** under the disc rim: a wall outside the lip (r 20–22.2) and a tooth that reaches in under it (r 17.8–22.2, z 27.9–29.7). Two at ±40° (front, clear of the arm's wire drop at +x) and two at 160° and 200° (back). 25° each, +0.7 g |

The lift load always acts along the Swing's own x axis (front or back), so a front pair and a back pair cover every arm pose. All running clearances are 0.3 mm.

The hooks line up with the notches **only when the base is at yaw −90°** (the Swing's front pointing to −y). That is the one place it goes on and comes off.

## Fitting (replaces steps 2b and 3 in `spanner_build/README.md`)

1. Base servo screwed in and **tested** (sweep it end to end). Lower the track straight down over it, legs on the foot straddling the cross arms, and **glue it to the foot with 2-part epoxy** on the leg feet (sand and clean both faces first; not hot glue). Let it cure before step 3: the hooks pull up on the track, so it must not lift. After this the base servo can't come out without breaking the track off. Full steps: `spanner_build/README.md` step 2b.
2. Fix the horn to Swing v4 as for v3 (recess, 2 × M2 × 6 from below). Use horn holes **at r ≤ 12 mm**: the screw heads must stay inside the track's r 14 inner edge.
3. Run the base servo to the end of its travel where the arm will point to **−y** (yaw −90°). Lower the Swing + horn onto the spline with the hooks in the notches.
4. Drive the SG90 horn screw through the Ø5 hole in the bay floor.
5. Move the base servo away from that end. The hooks turn under the lip: **locked**. Try to lift the Swing: it should rise no more than ~0.3 mm.
6. Fit the shoulder servo and the arm as before.

**To remove:** take the horn screw out, run the base to the −y end, lift.

## Firmware

Keep the base at least **20° away from the −y end** in normal use (from 20° on, each pair has at least 25° of tooth under the lip). In `05_firmware/micro_arm/micro_arm.ino` that means `lo[0] = 20` if servo 0° is the −y end, or `hi[0] = 160` if 180° is. Check which end it is on the real arm before changing it. The firmware is not changed yet.

## Checks (`python3 make_twist_lock.py`, output in `checks.txt`)

- Track vs `Foot_v2_wide` and the base SG90: 0.000 mm³.
- Swing v4 vs the track over a full turn (5° steps): 0.000 mm³. Hooks vs foot and SG90: 0.000 mm³.
- Hooks vs link 1, shoulder −10° to 180°: no contact. Below −10° link 1 already runs into the Swing disc itself.
- Dropping the Swing in at yaw −90°: 0.000 mm³ (goes in). At yaw 0: 72.6 mm³ (blocked).
- Lifting it 1 mm anywhere from yaw −70° to +90°: blocked (≥ 19 mm³ overlap).
- Tooth under the lip over that range: front ≥ 25°, back ≥ 25°.

CAD only, not printed. The teeth are 1.8 mm thick PLA: fine for the ~4 N worst-case pull. Check the 0.3 mm clearances on the real print and sand the lip top if it rubs.

## Regenerate

```
python3 current_build/twist_lock/make_twist_lock.py
```

The video is made by `demo/` (three.js in headless Chromium + ffmpeg; see `demo/gen.py`).

Designed with AI assistance (Claude Code). Disclose this in the report per the brief.
