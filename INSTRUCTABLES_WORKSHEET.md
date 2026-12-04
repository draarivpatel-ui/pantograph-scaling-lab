# PantographLab Instructables Planning Worksheet

This is a student-authored planning worksheet for a possible Instructables entry. It is intentionally honest about scope: the repository currently contains CAD geometry, deterministic math audits, and an offline interactive studio. It does not contain physical print photographs, measured print results, contest registration proof, or a submission.

Relevant contest targets supplied with the project brief:

- Instructables "Made with Math" contest, deadline January 25.
- Instructables "Art and Sculpture" contest, deadline December 21.

Before entering anything, the entrant must read the current official rules, confirm eligibility, and complete any parent-consent requirements checked directly with the contest sponsor. Do not rely on this worksheet as legal or eligibility advice.

## 1. Working title

PantographLab - Affine-Scaling Drawing Linkage CAD Kit

## 2. One-sentence project summary

[WRITE YOUR OWN SENTENCE HERE]

Suggested factual starting point, to be rewritten in the entrant's own words:

I designed a printable four-bar parallelogram pantograph and an offline browser studio that demonstrate how a homothety enlarges a drawing by exactly 2x, 3x, or 4x.

## 3. Student prompt bullets:

Use these as prompts, not as finished prose:

- What I wanted to learn about dilation, vectors, and linkages: [WRITE HERE]
- Why I chose a pantograph instead of a software-only drawing tool: [WRITE HERE]
- What the anchor O, tracer P, and pen Q mean in my mechanism: [WRITE HERE]
- How I verified that O, P, and Q remain collinear: [WRITE HERE]
- What I changed after checking clearance, wall thickness, or collisions: [WRITE HERE]
- What a first-time builder should know before printing or assembling it: [WRITE HERE]
- What I would improve in the next revision: [WRITE HERE]

Every blank completed in the student's own words before submission.

## 4. Math explanation outline

Use vector names consistently:

1. Let u point along the first long link.
2. Let v point along the second long link.
3. With a = b = 30 mm, tracer P is reached by a u + b v.
4. Pen Q is reached by k a u + k b v.
5. Therefore Q = kP about anchor O.
6. Therefore O, P, and Q are collinear and OQ / OP = k.
7. Because a homothety scales all lengths by the same factor, the output drawing is similar to the input drawing.

Student check question: If P is 37 mm from O at 2x, where is Q?

Answer in student's words: [WRITE HERE]

## 5. CAD design summary

The current CAD model includes:

- two identical 120 mm indexed long links,
- one 90 mm indexed adjustable link,
- one fixed 30 mm short link,
- one rounded anchor foot,
- slotted snap-fit pivot pins,
- one stepped pencil collet and one stepped stylus collet,
- 6.30 mm ideal bores for 6.00 mm pins or pilots,
- recessed tactile ratio pips beside indexed holes (two, three, or four pips),
- 0.30 mm specified diametral pin clearance,
- 4.0 mm link thickness and 18.0 mm link width.

Inactive holes and adjustment tails are part of the physical bars at lower ratios. The collision audit includes those full physical extents.

## 6. Ratio setup table

| desired scale | long-link C/Q hole | link-4 P hole | student notes |
| --- | ---: | ---: | --- |
| 2x | 60 mm | 30 mm | [WRITE HERE] |
| 3x | 90 mm | 60 mm | [WRITE HERE] |
| 4x | 120 mm | 90 mm | [WRITE HERE] |

## 7. Build-step outline for a future physical prototype

These are planning steps only, not claims that the steps have already been performed:

1. Print one pin and one short sacrificial link as a fit test.
2. Measure actual bore and pin dimensions with calipers.
3. Adjust diametral clearance if the printer undersizes or oversizes holes.
4. Print the full link plate, pin plate, anchor foot, and collets only after the fit test is understood.
5. Place link 1 in the bottom moving layer from O through A to C.
6. Place link 2 and link 3 in the middle layer; they are parallel and must not touch outside their intended joints.
7. Place indexed link 4 in the top layer from B toward P.
8. Use slotted snap pins at O, A, B, and C, reserving the longer pin for the anchor-foot stack at O.
9. Insert the stylus collet downward through both layers at P and the pencil collet downward through the single end hole at Q.
10. Confirm that the parallelogram moves without forcing pins or bending links.
11. Trace a simple circle first, then inspect whether the output is the expected scale.

Physical-build notes, if actually performed later: [WRITE DATE, PRINTER, MATERIAL, SETTINGS, AND MEASUREMENTS TRUTHFULLY HERE]

## 8. Image plan

As shipped, this repository intentionally has no embedded physical photographs. Any future Instructables entry should use truthful original media only.

- [CAD RENDER OR SCREEN CAPTURE 1: interactive studio with O-P-Q ray]
- [CAD RENDER OR SCREEN CAPTURE 2: link plate hole indexing diagram]
- [CAD RENDER OR SCREEN CAPTURE 3: 2x/3x/4x SVG output comparison]
- [OPTIONAL REAL PHOTO ONLY IF ACTUALLY TAKEN: printed parts before assembly]
- [OPTIONAL REAL PHOTO ONLY IF ACTUALLY TAKEN: assembled pantograph in use]

Do not use stock photographs, generated fake photographs, or images belonging to other people. Do not caption a CAD render as a physical print.

## 9. Safety and scope notes

- The parts are educational demonstrators, not load-rated machine components.
- Do not use them in powered machinery, lifting devices, or safety-critical mechanisms.
- Pencils and stylus tips can be sharp; handle them appropriately.
- Snap-fit pins can crack if forced; use a fit test and appropriate material.
- Adult supervision may be appropriate for young builders, tools, and printer operation.

## 10. Contest fit outline

Made with Math angle:

- The project turns homothety, vectors, similar triangles, and parallelogram geometry into a visible drawing machine.
- The interactive studio shows live numeric residuals rather than asking viewers to trust the claim.

Art and Sculpture angle:

- The linkage converts small hand-drawn gestures into large precise affine copies.
- Preset and freehand SVG templates can be used as drawing prompts.

Student's own contest-fit paragraph: [WRITE HERE]

## 11. Honesty checklist before any submission

- [ ] Current official contest rules read directly by the entrant.
- [ ] Eligibility and parent-consent requirements checked, if applicable.
- [ ] Every blank completed in the student's own words.
- [ ] CAD renders labeled as CAD renders.
- [ ] Physical photographs included only if they are original and really show the entrant's build.
- [ ] No invented print dates, printer models, materials, measurements, or test results.
- [ ] No personal information beyond what the entrant intentionally chooses to provide to the contest sponsor.
- [ ] Entry submitted only by the entrant or an authorized parent/guardian through the official contest flow.

## 12. Current artifact status

Current status as distributed: CAD render and software artifact only; zero physical build claims.
