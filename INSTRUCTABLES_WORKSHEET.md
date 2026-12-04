# EllipsographLab Instructables Planning Worksheet

This worksheet is for a possible student-authored Instructables entry. It is intentionally explicit about scope: the repository currently contains CAD geometry, deterministic mathematical verification, and an offline interactive studio. It does not contain physical print photographs, measured physical results, proof of registration, or a submitted entry.

Contest target supplied with the project brief:

- Instructables “Made with Math”, deadline **January 25, 2027**.

Before entering anything, the entrant must read the then-current official rules, confirm eligibility, check age/parent-consent requirements, and use only the official entry flow. This worksheet is not legal, eligibility, or contest advice.

## 1. Working title

EllipsographLab — Trammel of Archimedes Exact Ellipse-Drawing CAD Kit

## 2. One-sentence project summary

[WRITE YOUR OWN SENTENCE HERE]

Factual starting point to rewrite in the entrant's own words:

I designed a compact trammel-of-Archimedes drawing kit and an offline geometry studio that show how two perpendicular sliding pivots make a pen trace an exact ellipse.

## 3. Student prompt bullets

Use these as prompts, not as finished prose:

- What I wanted to learn about ellipses, parameters, and envelopes: [WRITE HERE]
- Why the pen can draw a large ellipse even though the shuttles move only a short distance: [WRITE HERE]
- What the points P, A, and B mean in my mechanism: [WRITE HERE]
- How I checked that the pen really satisfies the ellipse equation: [WRITE HERE]
- Why the astroid appears as the envelope of the moving pivot segment: [WRITE HERE]
- What I changed after inspecting clearances or collisions: [WRITE HERE]
- What a future builder should measure before attempting a physical version: [WRITE HERE]
- What I would improve in the next revision: [WRITE HERE]

Every blank must be completed in the student's own words before any submission.

## 4. Math explanation outline

1. Let `L` be the distance between pivot holes A and B.
2. Put A on the x-track at `(L cos t, 0)`.
3. Put B on the y-track at `(0, L sin t)`.
4. The direction from A to B is `(-cos t, sin t)`.
5. Put the pen P a distance `b` behind A, opposite B.
6. Then `P = (a cos t, -b sin t)` because `L = a - b`.
7. Therefore `(x/a)^2 + (y/b)^2 = cos²t + sin²t = 1`.
8. The ellipse eccentricity is `e = sqrt(1 - b²/a²)`.
9. The focal distance is `c = sqrt(a² - b²)`, so the foci are `(±c, 0)`.
10. The moving pivot segment's line family has the astroid envelope `|X|^(2/3) + |Y|^(2/3) = L^(2/3)`.

Student check question: if `a = 108 mm` and `b = 72 mm`, what are `L`, `e`, and `c`?

Answer in student's words: [WRITE HERE]

## 5. CAD design summary

The current CAD artifact includes:

- a `110 × 110 × 8 mm` base plate,
- perpendicular crossing dovetail grooves open at the plate ends,
- 8 mm top groove openings widening to 11 mm at the groove floor,
- two 20 mm long sliding shuttle blocks,
- stepped vertical pivot pins with 5 mm nominal shaft diameter,
- a 140 mm long capsule-shaped indexed drawing arm,
- ten holes on a 12 mm pitch,
- a default pen/pivot hole map of P-A-B at 0-72-108 mm,
- an integral slip-fit pen collet sleeve,
- 0.35 mm radial pin clearance and at least 0.335239 mm dovetail wall-normal clearance in the nominal CAD design.

Inactive holes remain part of the physical arm. The audit includes the full arm and shuttle envelopes rather than only the active pin-to-pin line.

## 6. Default geometry table

| quantity | value | student notes |
| --- | ---: | --- |
| semi-major `a` | 108 mm | [WRITE HERE] |
| semi-minor `b` | 72 mm | [WRITE HERE] |
| pivot spacing `L = a-b` | 36 mm | [WRITE HERE] |
| eccentricity `e` | 0.7453559925 | [WRITE HERE] |
| focal distance `c` | 80.49844719 mm | [WRITE HERE] |
| full ellipse size | 216 × 144 mm | [WRITE HERE] |

## 7. Future physical-prototype planning steps

These are planning steps only, not claims that they have already been performed:

1. Review the CAD geometry and decide whether the compact high-leverage arm is appropriate for the intended paper size.
2. Fabricate only a small sacrificial fit study first if a printer is available.
3. Measure actual hole, pin, and dovetail dimensions independently; do not assume nominal CAD dimensions survive manufacturing unchanged.
4. Adjust clearances for the chosen fabrication process.
5. Fabricate the base, two shuttles, and arm only after the fit study is understood.
6. Assemble the x pivot at the 72 mm hole and the y pivot at the 108 mm hole for the default 108 × 72 mm semi-axis pair.
7. Move the arm slowly by hand through full poses before attempting to draw.
8. Use a large enough sheet that the pen path remains outside the base plate footprint.
9. Record truthful measurements and failure modes if a physical version is actually made.

Physical-build notes, if actually performed later: [WRITE DATE, MACHINE, MATERIAL, SETTINGS, MEASUREMENTS, AND FAILURES TRUTHFULLY HERE]

## 8. Image plan

As shipped, this repository intentionally has no embedded physical photographs. A future entry should use truthful original media only.

- [CAD RENDER OR SCREEN CAPTURE 1: browser studio showing ellipse, shuttles, and astroid]
- [CAD RENDER OR SCREEN CAPTURE 2: base plate dovetail cross-track]
- [CAD RENDER OR SCREEN CAPTURE 3: indexed drawing arm hole map]
- [CAD RENDER OR SCREEN CAPTURE 4: SVG export with equation and foci]
- [OPTIONAL REAL PHOTO ONLY IF ACTUALLY TAKEN: fabricated parts before assembly]
- [OPTIONAL REAL PHOTO ONLY IF ACTUALLY TAKEN: assembled mechanism in use]

Do not use stock photographs, generated fake photographs, or images belonging to other people. Do not caption a CAD render as a physical object.

## 9. Safety and scope notes

- The parts are educational demonstrators, not load-rated machine components.
- Do not use them in powered machinery, lifting devices, or safety-critical mechanisms.
- Pen and pencil tips can be sharp.
- Small printed parts can break or become choking hazards if actually fabricated.
- Adult supervision may be appropriate for young builders, tools, and printer operation.
- The compact arm has high geometric leverage, so nominal joint clearance can be amplified at the pen in a physical version.

## 10. Made-with-math contest fit outline

Possible factual themes, to be rewritten by the entrant:

- The mechanism turns `cos²t + sin²t = 1` into a visible ellipse-drawing machine.
- The project connects parametric equations, semi-axes, eccentricity, foci, envelopes, and calculus.
- The interactive studio shows live residuals instead of asking viewers to trust a static claim.
- The compact inverse relationship `L = a-b` is a design insight: large output ellipses can come from short perpendicular shuttle travel.

Student's own contest-fit paragraph: [WRITE HERE]

## 11. Honesty checklist before any submission

- [ ] Current official contest rules read directly by the entrant.
- [ ] Eligibility and parent-consent requirements checked, if applicable.
- [ ] Every blank completed in the student's own words.
- [ ] CAD renders labeled as CAD renders.
- [ ] Physical photographs included only if original and really showing the entrant's build.
- [ ] No invented dates, printer models, materials, measurements, photographs, or test results.
- [ ] No personal information beyond what the entrant intentionally chooses to provide through the official contest flow.
- [ ] Entry submitted only by the entrant or an authorized parent/guardian through the official contest flow.

## 12. Current artifact status

Current status as distributed: CAD render and software artifact only; zero physical build claims.
