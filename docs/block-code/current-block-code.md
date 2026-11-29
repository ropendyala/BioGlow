# BioGlow Current Block Code (SPIKE Word Blocks)

Transcribed directly from the five `.llsp3` run files at the repo root, with the
original mission notes from each program. Use this as the source when converting
each run to Python. Nothing here has been changed.

**How to read this**
- Run names follow the file names. Mission names come from the notes written in the code, with official names from `docs/reference/game-requirements-field-reference.pdf`.
- **File names and in-code notes disagree** in several runs; each run lists both so you can confirm the right one.
- Motors: A+C are the drive pair. B and D are attachment motors. Directions are as stored in the file (clockwise / counterclockwise).
- Steer values: positive = right, negative = left. Units are mixed (inches, cm, rotations) exactly as in the blocks.
- Section headings in italics-bold are added to group steps by mission; they are not blocks.

| Run | File | Missions per in-code notes | Missions per file name | Needs confirming |
| :--- | :--- | :--- | :--- | :--- |
| Run 1 | `Run 1 mission 3 5 6.llsp3` | M03 Flip the Rock, M05 Reaching Roots, M04 Lucky Leaves | M3, M5, M6 | M04 or M06 |
| Run 2 | `Run2-mission 8 15.llsp3` | M13 Keystone Species, M08 Tangled Vine | M8, M15 | M13 or M15 |
| Run 3 | `Run3-mission1 3.llsp3` | M01 Drone Survey (1a, 1b), then unlabeled moves | M1, M3 | what follows M01 |
| Run 4 (Medha) | `Run 4 Medha Mission 15-8-11-New.llsp3` | M15 Biocentric Architecture, M06 Leafcutter Frenzy, M11 Window to the Past | M15, M8, M11 | M06 or M08 |
| Run 5 | `run 5-Mission 7 14.llsp3` | M07 Humongous Fungus, M13 Keystone Species | M7, M14 | M13 or M14 |

---

## Helper blocks (defined in the Run 1 and Run 3 files; not called by the main scripts)

| Helper | Definition |
| :--- | :--- |
| Turn Left (degrees) | Reset yaw; drive left −50, right 50 (%); wait until abs(yaw) > degrees; stop |
| Turn Right (degrees) | Reset yaw; drive left 100, right −100 (%); wait until abs(yaw) > degrees; stop |
| Straight (Degrees, Speed) | Movement motors A+C, hold at stop; reset C encoder and yaw; repeat until C position ≥ Degrees: set speed, steer = 0 − yaw × 1.4; stop |

---

### Run 1: M03 Flip the Rock, M05 Reaching Roots, M04 Lucky Leaves

Source file: `Run 1 mission 3 5 6.llsp3`

| # | Block | Note in code |
| ---: | :--- | :--- |
| 1 | Set movement motors to A+C |  |
| 2 | Motor B run clockwise 1 rotations |  |
| | **M03 Flip the Rock (flag down)** | |
| 3 | Set movement speed to 20% | Mission 3 |
| 4 | Move forward 10.5 inches | Flag is down |
| | **Return toward Home, wait before the next mission** | |
| 5 | Set movement speed to 75% |  |
| 6 | Move back 8 inches | Time for Mission 5 home we come |
| 7 | Wait 3 seconds |  |
| | **M05 Reaching Roots** | |
| 8 | Set movement speed to 30% |  |
| 9 | Move forward 22 inches | Mission 5 |
| 10 | Motor D run counterclockwise 0.1 rotations |  |
| 11 | Move forward 0.1 rotations |  |
| 12 | Motor D set speed to 100% |  |
| 13 | Motor D run counterclockwise 2 rotations |  |
| | **M04 Lucky Leaves (katydid move; file name says M06)** | |
| 14 | Set movement speed to 50% |  |
| 15 | Move back 8.5 inches | Mission 4 katydid move |
| 16 | Steer left 30 for 0.2 rotations |  |
| 17 | Motor B run counterclockwise 1 rotations |  |
| 18 | Move forward 2.5 inches |  |
| 19 | Motor B run clockwise 0.75 rotations |  |
| | **Return home** | |
| 20 | Move back 12 inches | Come back home |
| 21 | Steer right 80 for 0.3 rotations |  |
| 22 | Move back 10 inches |  |


---

### Run 2: M13 Keystone Species, M08 Tangled Vine

Source file: `Run2-mission 8 15.llsp3`

**Script 1**

| # | Block | Note in code |
| ---: | :--- | :--- |
| 1 | Set movement motors to A+C |  |
| 2 | Set movement speed to 30% |  |
| | **M13 Keystone Species (per note; file name says M15)** | |
| 3 | Move forward 19 inches | missionm 13 |
| 4 | Steer left 60 for 0.5 rotations |  |
| 5 | Move forward 3.9 inches |  |
| 6 | Motor D run clockwise 1 rotations |  |
| 7 | Motor D run counterclockwise 1 rotations |  |
| | **M08 Tangled Vine** | |
| 8 | Move back 2.5 inches | Mission 8 |
| 9 | Motor D run counterclockwise 1 rotations |  |
| | **Coming back from M13** | |
| 10 | Steer left 35 for 0.3 rotations | coming back from mission 13 |
| 11 | Motor D run counterclockwise 1 rotations |  |
| 12 | Motor B run counterclockwise 1 rotations |  |
| 13 | Move forward 7 inches |  |
| 14 | Steer right 15 for 0.2 rotations |  |
| 15 | Move forward 0.3 inches |  |
| | **Move the extension out from under the red (task not named in code)** | |
| 16 | Steer right 10 for 0.3 rotations | To move the extension from under the red |
| 17 | Motor B set speed to 150% |  |
| 18 | Motor B run clockwise 2 rotations |  |
| 19 | Move back 0.2 inches |  |
| 20 | Motor B run clockwise 1 rotations |  |
| | **Back home** | |
| 21 | Move back 2.5 inches | Back home |
| 22 | Motor B run clockwise 1 rotations |  |
| 23 | Steer left 80 for 0.3 rotations |  |
| 24 | Move forward 8 inches |  |
| 25 | Steer left 60 for 0.5 rotations |  |
| 26 | Move forward 15 inches |  |

**Script 2 (separate, unattached stack)**

| # | Block | Note in code |
| ---: | :--- | :--- |
| 1 | Move forward 15 inches |  |
| 2 | Steer left 45 for 0.4 rotations |  |
| 3 | Move forward 4.5 inches |  |
| 4 | Motor D set speed to 50% |  |
| 5 | Motor D run counterclockwise 1 rotations |  |
| 6 | Motor D run clockwise 1 rotations |  |
| 7 | Move back 1.5 inches |  |
| 8 | Steer left 35 for 0.3 rotations |  |
| 9 | Motor B run counterclockwise 1 rotations |  |
| 10 | Move forward 4 inches |  |
| 11 | Steer left 20 for 0.2 rotations |  |
| 12 | Move forward 1 inches |  |
| 13 | Steer right 10 for 0.2 rotations |  |
| 14 | Motor B run clockwise 1 rotations |  |
| 15 | Move back 4 inches |  |
| 16 | Motor B run clockwise 1 rotations |  |
| 17 | Steer left 80 for 0.3 rotations |  |
| 18 | Move forward 10 inches |  |
| 19 | Steer left 80 for 0.3 rotations |  |
| 20 | Move forward 15 inches |  |

The second script is a separate stack with no start block, shown beside the first in the editor. Its first block repeats `Move forward 15 inches`, the last block of Script 1, so it may be a continuation, a duplicate, or a leftover. **Confirm whether it runs.**

---

### Run 3: M01 Drone Survey, then M03 (to confirm)

Source file: `Run3-mission1 3.llsp3`

| # | Block | Note in code |
| ---: | :--- | :--- |
| 1 | Set movement motors to A+C |  |
| 2 | Set movement speed to 50% |  |
| | **M01 Drone Survey** | |
| 3 | Move forward 5 inches |  |
| 4 | Steer right 45 for 0.4 rotations |  |
| 5 | Move forward 3.1 inches |  |
| 6 | Motor D run clockwise 0.5 rotations |  |
| 7 | Move back 7 inches |  |
| 8 | Motor D run clockwise 1 rotations |  |
| 9 | Wait 3 seconds |  |
| | **M01 continued (notes 1a and 1b)** | |
| 10 | Move forward 3 rotations | Mission 1a. |
| 11 | Steer left 55 for 0.8 rotations | mission 1b |
| | **Unlabeled (file name suggests M03)** | |
| 12 | Wait 1 seconds |  |
| 13 | Set movement speed to 20% |  |
| 14 | Steer right 20 for 0.1 rotations |  |
| 15 | Move back 0.2 rotations |  |
| 16 | Steer right 90 for 0.5 rotations |  |
| 17 | Set movement speed to 50% |  |
| | **Going back** | |
| 18 | Move back 1.5 rotations | Going back |
| 19 | Steer left 35 for 0.4 rotations |  |
| 20 | Move forward 33 cm |  |
| 21 | Steer right 40 for 0.5 rotations |  |
| 22 | Move forward 3 rotations |  |


---

### Run 4 (Medha): M15 Biocentric Architecture, M06 Leafcutter Frenzy, M11 Window to the Past

Source file: `Run 4 Medha Mission 15-8-11-New.llsp3`

**Script 1**

| # | Block | Note in code |
| ---: | :--- | :--- |
| 1 | Set movement motors to A+C |  |
| | **M15 Biocentric Architecture (dock)** | |
| 2 | Move forward 18 cm |  |
| 3 | Motor B set speed to 60% | missiom 15 |
| 4 | Motor B run counterclockwise 1.5 rotations |  |
| 5 | Move forward 0.8 cm |  |
| 6 | Motor B set speed to 15% | Reduce speed and comeup |
| 7 | Motor B run clockwise 0.6 rotations |  |
| 8 | Set movement speed to 15% |  |
| 9 | Move forward 2 cm |  |
| 10 | Set movement speed to 50% |  |
| 11 | Move back 7 cm |  |
| 12 | Motor B set speed to 75% |  |
| 13 | Motor B run clockwise 0.5 rotations |  |
| 14 | Wait 3 seconds |  |
| | **M06 Leafcutter Frenzy (file name says M08)** | |
| 15 | Set movement speed to 50% | mission 6 |
| 16 | Move forward 40 cm |  |
| 17 | Steer left 100 for 0.2 rotations |  |
| 18 | Move forward 20 cm |  |
| 19 | Set movement speed to 15% |  |
| 20 | Steer right 90 for 0.4 rotations |  |
| 21 | Set movement speed to 10% |  |
| 22 | Move forward 11 cm |  |
| | **M11 Window to the Past** | |
| 23 | Set movement speed to 50% |  |
| 24 | Move back 10 cm | window to the past |
| 25 | Steer left 100 for 0.3 rotations |  |
| 26 | Move back 18 cm |  |
| | **Going back home** | |
| 27 | Steer left 45 for 0.2 rotations | going back home |
| 28 | Move back 10 cm |  |
| 29 | Steer right 30 for 0.2 rotations |  |
| 30 | Move back 30 cm |  |

**Script 2 (separate, unattached stack)**

| # | Block | Note in code |
| ---: | :--- | :--- |
| 1 | Move forward 7 cm |  |
| 2 | Steer left 55 for 0.4 rotations |  |
| 3 | Move forward 24 cm |  |
| 4 | Steer right 23 for 0.3 rotations |  |
| 5 | Move forward 10 cm |  |
| 6 | Steer right 45 for 0.35 rotations |  |
| 7 | Move forward 10 cm |  |
| 8 | Steer right 25 for 0.4 rotations |  |
| 9 | Set movement speed to 10% |  |
| 10 | Move forward 15 cm |  |
| 11 | Set movement speed to 50% |  |
| 12 | Move back 5 cm |  |
| 13 | Steer right 93 for 0.4 rotations |  |
| 14 | Move forward 5 inches |  |
| 15 | Move back 5 inches |  |
| 16 | Steer left 30 for 0.2 rotations |  |
| 17 | Move forward 6 cm |  |
| 18 | Steer right 30 for 0.2 rotations |  |
| 19 | Move forward 15 inches |  |

The second script is a separate stack with no start block and no notes. The file name lists M08, so this may be M08 Tangled Vine. **Confirm what it does and whether it runs.** The first script sets no movement speed before its first move.

---

### Run 5: M07 Humongous Fungus, M13 Keystone Species

Source file: `run 5-Mission 7 14.llsp3`

| # | Block | Note in code |
| ---: | :--- | :--- |
| 1 | Set movement motors to A+C |  |
| | **Setup: attachments out** | |
| 2 | Motor B run clockwise 1 rotations |  |
| 3 | Motor D run clockwise 1 rotations |  |
| | **M07 Humongous Fungus** | |
| 4 | Set movement speed to 50% |  |
| 5 | Move forward 13.2 inches | Mission 7, go forward |
| 6 | Motor B run counterclockwise 1 rotations |  |
| 7 | Move forward 2.5 inches | so that the extension goes underneath the humungous funs  Changed from 2.25in to 2.5 in |
| 8 | Motor B run clockwise 0.7 rotations |  |
| 9 | Move back 1.5 inches | Change from 2 in to 1.5 in |
| 10 | Motor B run clockwise 0.5 rotations | Removed the B speed set to 1000 |
| 11 | Motor B run counterclockwise 1 rotations |  |
| 12 | Motor B run clockwise 1 rotations |  |
| | **M13 Keystone Species (dock; file name says M14)** | |
| 13 | Motor D run counterclockwise 1 rotations | mission 13 |
| 14 | Steer right 50 for 0.3 rotations |  |
| 15 | Move forward 1 inches |  |
| 16 | Motor D set speed to 100% |  |
| 17 | Motor D run clockwise 1 rotations |  |
| 18 | Move back 2 inches |  |
| | **Back turn and return** | |
| 19 | Steer left 35 for 0.6 rotations | this is a back turn. |
| 20 | Move back 20 inches |  |

The file also holds two one-block stacks with no start block (`Motor B set speed to 20%` and `Motor D run clockwise 1 rotation`). They look like leftovers. The note "Removed the B speed set to 1000" refers to an earlier edit.
