# Drake peg-in-hole

Will a pin still go into its hole if the robot is a little off? This project builds up to that question step by step in [Drake](https://drake.mit.edu), starting with the basics: can we trust the contact force in the simulation?

**Status:** steps 1 to 3 are here. The hole comes in step 4.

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
./run.sh python src/step3_plot.py                       # draw the chart
```

Steps 1 and 3 use hydroelastic contact unless you add `--contact point`. Those point contact runs report a failed check on purpose, because the force does not stay steady.

## What is in here

- `src/`: the simulations. `make_parts.py` calculates the pin's mass and shape from its real dimensions, and `hand.py` is the spring and damper.
- `models/`: the generated pin and plate
- `docs/step1`, `docs/step2`, `docs/step3`: a notebook page for each step, with diagrams and every mistake we made. Download and open `index.html` in a browser.
- `docs/*/attempts`: the failed attempts, kept on purpose

## Limits

Simulation only. Nothing here has been compared with a real robot. Friction (0.6 static, 0.42 sliding) is a typical value for dry steel, not a measurement. The hand is an ideal spring and damper, not a robot arm.

Built with the help of an AI assistant (Claude Code).
