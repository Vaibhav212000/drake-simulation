# Drake peg-in-hole

Will a pin still go into its hole if the robot is a little off? This project builds up to that question step by step in [Drake](https://drake.mit.edu), starting with the basics: can we trust the contact force in the simulation?

**Status:** all 8 steps are here.

![Where the pin touches the plate: hydroelastic contact over the whole face, point contact at one spot](docs/step2/contact_compare.png)

## Step 1: a steel pin rests on a plate

The pin is a real part: an ISO 8734 dowel pin, 20 x 100 mm, 246 g. Its weight is 2.415 N, so the plate must feel 2.415 N.

Drake can calculate contact in two ways:

- **Point contact** acts at single points. Here it is one point on the pin's rim, so the pin rocks and the force jumps.
- **Hydroelastic contact** spreads the force over the whole face, so the pin stands still.

## Step 2: force over time

The pin falls 5 mm onto the plate, once with each model.

![Force over time for both contact models](docs/step2/force_comparison.png)

| | Point contact | Hydroelastic |
|---|---|---|
| Highest force at landing (1 ms steps) | 78.7 N | 80.3 N |
| Average force at rest | 2.415 N | 2.415 N |
| Settles within 2% of the weight after | 2.8 s | 0.05 s |

The landing peak depends on the time step, so it is not a real impact force. Three checks run on the log: the average force equals the weight, every step obeys Newton's second law, and the landing impulse matches the change in motion.

## Step 3: a soft hand pushes the pin

A robot doesn't drop a part, it holds it and pushes. Here the "hand" is a spring and a damper (impedance control): it moves down slowly, and the spring pushes the pin onto the plate with 5 N. If the pin gets stuck later, the force grows gently instead of jumping.

The plate should feel the weight plus the push: 2.415 + 5 = **7.415 N**.

![Force on the plate while the hand lowers the pin and pushes](docs/step3/hand_force.png)

| | Point contact | Hydroelastic |
|---|---|---|
| Average force while pushing | 7.385 N | 7.415 N |
| Swing | 0.31 N | 0.00 N |
| Pin sinks into the plate | 0.015 mm | less than 0.001 mm |

Hydroelastic contact gives the expected force and stays quiet, so the next steps use it. The spike at first touch lasts one time step and is not a real force.

## Step 4: into the hole

The soft hand pushes the pin into a hole, 25 mm deep with 0.25 mm free on each side. The hand is centred, 1 mm off or 2 mm off.

![Final position and force: centred and 1 mm off go in, 2 mm off sticks on the edge](docs/step4/hole_three_cases.png)

| Hand position | Result | Force at the end |
|---|---|---|
| Centred | goes in | 7.415 N |
| 1 mm off | the chamfer guides it in | 7.415 N |
| 2 mm off | **stuck on the edge** | 57.2 N |

The chamfer (0.94 mm) plus the gap (0.25 mm) can correct about 1.19 mm, so 1 mm works and 2 mm doesn't. The force shows it: if it climbs right at the entrance, the pin is sitting on the edge.

The small bump at 1 mm off (1.55 N) is too high. Theory gives about 0.56 N. The fast hand and Drake's default contact damping cause the difference.

## Step 5: how much error is allowed

Many insertions, each with a different offset or tilt. A pin is stuck if it needs more than 20 N, or if it stops before the bottom.

![Push needed at each offset, and a map of offset and tilt](docs/step5/limits.png)

- **Offset:** up to 1.2 mm the pin needs less than 2 N. At 1.4 mm it is stuck. Geometry says 1.19 mm.
- **Tilt:** up to 1.5° goes in, if the tip is no more than 1 mm off. At 2° it jams at about 22 mm of the 25 mm.

The depth tells a robot what to fix. If the force climbs at the entrance, move sideways. If it climbs deep inside, straighten the pin.

The exact limit in the simulation is 1.32 mm, a little too kind. Harder contact brings it down to 1.24 mm, because a soft pin squeezes past the edge.

## Step 6: does it agree with theory?

Yes, to within 5%, if the hand moves slowly and contact damping is off. Two things were calculated by hand and compared: the push needed to slide into the hole, and the depth where a tilted pin touches both walls.

![Theory and simulation side by side](docs/step6/theory_check.png)

This also explains the high force in step 4 (1 mm off):

| Hand speed | Contact damping | Highest push |
|---|---|---|
| 15 mm/s | Drake's default | 1.55 N |
| 15 mm/s | off | 1.01 N |
| 2 mm/s | Drake's default | 0.64 N |
| 2 mm/s | off | 0.58 N |
| **Theory** | | **0.56 N** |

Not checked: how hard a jammed pin pushes back after both sides touch.

## Step 7: what matters most

Change one setting at a time and search again for the most offset and tilt that still go in.

![Most tilt and most offset for each setting](docs/step7/what_matters.png)

- **Gap:** matters most, but for tilt. With 0.02 mm instead of 0.25 mm, only 0.4° of tilt is possible instead of 1.7°.
- **Friction:** less friction allows more tilt.
- **Offset:** changes little, because the chamfer sets most of it.
- **Time step:** almost no effect, so the result does not come from a simulation setting.

The tilt limits depend on how hard this hand can push (about 10 N near the bottom), so compare the bars with each other.

## Step 8: CAD files in, pass or fail out

The program reads a pin and a board from CAD files (STEP), finds the hole that fits, and tests eight insertions with a robot that is up to 1 mm and 1° off. The parts are from a [NIST](https://www.nist.gov/node/1632881) practice task board. This time the hole is round.

![Reports: the 16 mm pin passes all eight tests, the 8 mm pin fails six](docs/step8/reports.png)

| | 16 mm pin | 8 mm pin |
|---|---|---|
| Result | **PASS**, 8 of 8 | **FAIL**, 2 of 8 |
| Goes in up to, simulation | 1.79 mm | 0.91 mm |
| Goes in up to, chamfer + gap | 1.70 mm | 0.86 mm |

The small pin fails because its chamfer is only 0.8 mm wide. The report says what to change: place it within 0.8 mm, or use a wider chamfer.

## Run it

You need Linux and Docker.

```bash
git clone https://github.com/Vaibhav212000/drake-simulation.git
cd drake-simulation
docker build -t drake-peg .
./run.sh python tests/check_setup.py                    # is Drake working?
./run.sh python src/step1_peg_on_plate.py --hold        # 3D view at http://localhost:7000
./run.sh python src/step2_force_log.py                  # simulate and check
./run.sh python src/step2_plot.py                       # draw the chart
./run.sh python src/step2_show_contact.py --hold        # see the contact area
./run.sh python src/insert.py plate                     # the hand pushes the pin
./run.sh python src/insert.py plate --contact point     # the same with point contact
./run.sh python src/insert.py hole                      # into the hole, centred
./run.sh python src/insert.py hole --offset 1           # 1 mm off
./run.sh python src/insert.py hole --offset 2           # 2 mm off, gets stuck
./run.sh python src/step3_plot.py                       # draw the step 3 chart
./run.sh python src/step4_plot.py                       # draw the step 4 chart
./run.sh python src/step5_sweep.py offset               # 21 runs, straight pin
./run.sh python src/step5_sweep.py tilt                 # 78 runs, offset and tilt
./run.sh python src/step5_sweep.py limits               # search for the exact limit
./run.sh python src/step5_plot.py                       # draw the step 5 chart
./run.sh python src/step6_runs.py                       # 12 slow runs
./run.sh python src/step6_theory.py                     # compare with theory and draw the chart
./run.sh python src/step7_sweep.py 0                    # then 1 and 2: 126 runs in total
./run.sh python src/step7_plot.py                       # draw the step 7 chart
curl -o results/nist.zip https://www.nist.gov/system/files/documents/2020/08/24/STEP_Files.zip
./run.sh python src/unpack_nist_parts.py                # check and unpack three CAD files
./run.sh python src/assemble.py cad/nist/RGOCG16-50_16mm.STEP cad/nist/IROS2020_Practice_Base.STEP nist16
./run.sh python src/assemble.py cad/nist/RGOCG8-50_8mm.STEP cad/nist/IROS2020_Practice_Base.STEP nist8
```

The two step 8 runs took about 15 minutes each on a slow laptop. Their reports are `results/nist16/report.html` and `results/nist8/report.html`. The CAD files are not in this repository, because I found no licence for them.

Steps 1 and 3 to 7 use hydroelastic contact unless you add `--contact point`. Those point contact runs report a failed check on purpose, because the force does not stay steady. The 2 mm run also fails two checks on purpose, because the pin gets stuck.

## What is in here

- `src/`: the simulations. `make_parts.py` calculates the pin's mass and shape from its real dimensions, and `hand.py` is the spring and damper.
- `models/`: the generated pin and plate
- `docs/step1`, `docs/step2`, `docs/step3`, `docs/step4`, `docs/step5`, `docs/step6`, `docs/step7`, `docs/step8`: a notebook page for each step, with diagrams and every mistake we made. Download and open `index.html` in a browser.
- `docs/*/attempts`: the failed attempts, kept on purpose

## Limits

Simulation only. Nothing here has been compared with a real robot. Friction (0.6 static, 0.42 sliding) is a typical value for dry steel, not a measurement. The hand is an ideal spring and damper, not a robot arm. In steps 4 to 7 the hole is a slot (two walls and a floor), not round. Step 8 assumes steel parts and a 0.3 kg gripper.

Built with the help of an AI assistant (Claude Code).
