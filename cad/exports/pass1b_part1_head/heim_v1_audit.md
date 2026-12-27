# ALICE v1.1 · Pass 1B head and neck · Heim revision 1

**Five CAD poses passed.** FreeCAD 26.3.0. The [full B-Rep report](../pass1b_part1_verification_report.json) includes individual joint results and the separate assembly checks.

| Pose | Captured ends | Maximum swivel | Cable length | Rod overlap | Cable overlap | Top height |
|---|---:|---:|---:|---:|---:|---:|
| Standing neutral | 12/12 | 13.49° | 70.50001 mm | 0 mm³ | 0 mm³ | 530.47 mm |
| Excited high lift | 12/12 | 17.27° | 70.50001 mm | 0 mm³ | 0 mm³ | 545.59 mm |
| Curious head tilt | 12/12 | 23.56° | 70.50000 mm | 0 mm³ | 0 mm³ | 539.93 mm |
| Slope horizon level | 12/12 | 21.88° | 70.49999 mm | 0 mm³ | 0 mm³ | 528.05 mm |
| Fold to carry pod | 12/12 | 18.53° | 70.50000 mm | 0 mm³ | 0 mm³ | 338.80 mm |

## Capture and seating

- The maximum measured socket center error was 5.73e-14 mm against a 0.02 mm limit. The maximum seating error was 6.23e-14 mm against a 0.01 mm limit.
- Each rigid 44.6444 mm tie-rod has a 4 mm shaft and two 7.2 × 3.4 mm eyes clocked 14° apart. The 2.65 mm spherical seats surround 2.50 mm balls. Relieved mouths retain the ball while clearing the spacer pilots.
- All 12 local rod ends cleared both −26° and +26° in the neutral rod plane. These 24 checks are separate from the five complete assemblies. The B-Rep volume tolerance was 0.001 mm³ per pair.
- The lower ball plane sits 8.1 mm outboard of the 36.6 mm servo shaft circle. The upper ball centers are 8 mm below the head origin. Six inclined tapped lugs form one solid with the plate.
- The copper electrode sits beneath a continuous 1.7 mm white crown. The 7.5 mm cable has a fixed 70.5 mm centerline. Its last Bézier handle extends along the negative head normal from the head endpoint.

## Physical checks still pending

The stud and nut use nominal M2.5 cylindrical thread envelopes and integral pilots. Confirm thread engagement, locking method, bearing assembly, tolerances and load capacity before fabrication. The tightest sampled cable centerline radius was 4.23 mm in fold. Confirm bend and fatigue limits for the selected cable. These discrete checks do not establish full swept travel or G1 hardware acceptance.

## Reproduction

Use FreeCAD Python with the project environment to run the CAD scripts from the ALICE root. The capture tests reopen the saved neck and include deliberately damaged copies.

1. Run `cad/build_pass1b_head.py`.
2. Run `cad/verify_pass1b_head.py` and `cad/test_pass1b_capture.py`.
3. Run `cad/render_pass1b_head.py`.
4. Run `test_alice_spec.py` with Studio Python and `-B -S`.

The six capture tests and all 18 specification tests passed.

[Joint macro](stewart_heim_joint_macro.png) · [Neck close-up](stewart_neck_closeup.png) · [Four poses](floating_head_4poses_sheet.png) · [Front view](hero_front_3quarter.png)

## Artifact identifiers

| File | SHA-256 |
|---|---|
| ALICE_Stewart_Neck_And_Head.FCStd | `e789099242208f2c2ba46f8e4e328c33b24dad139df7fa0da47df06333002f5b` |
| ALICE_Pass1B_Part1_Body_And_Head.FCStd | `ea80bded37876a2ff67dff41f43f7577b9e2c1cb315c20cbc9b9f93b1bc1c077` |
| pass1b_part1_verification_report.json | `604bd6ad6595320dd7a2d1f014e3f17d628011f1b5be80f124d4d540bd36b9ec` |
| ALICE_1B1_CuriousTilt.step | `e43ef0b6c0b29d7bfffd12cf5c0aa583f3246d7435ac39f5081ad637efedabd3` |
| ALICE_1B1_FoldCarry.step | `1ee2f16a4b4fec9773cff94e7cabbaea2e873f34bde4c93e70cb5c485e9f259c` |
| ALICE_1B1_Neutral.step | `6c61fc8d438e7243fd900556edbc40b4637bf38db1f0badaa8616f5a1cb12db0` |

The assembly camera and shaded display were corrected after the mechanical audit. Only `GuiDocument.xml` changed. The original assembly SHA-256 was `519120835664a6a911ae5e4c886479d4eb552a2d28a362a592a58b42aba995ad`.
