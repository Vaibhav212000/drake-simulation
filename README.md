# Drake peg-in-hole

Will a pin still go into its hole if the robot is a little off? This project builds up to that question step by step in [Drake](https://drake.mit.edu), starting with the basics: can we trust the contact force in the simulation?

**Status:** steps 1 and 2 are here. The hole comes in later steps.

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
```

Step 1 uses hydroelastic contact. Add `--contact point` to compare. That run reports a failed check on purpose, because the force does not stay steady.

## What is in here

- `src/`: the simulations. `make_parts.py` calculates the pin's mass and shape from its real dimensions.
- `models/`: the generated pin and plate
- `docs/step1`, `docs/step2`: a notebook page for each step, with diagrams and every mistake we made. Download and open `index.html` in a browser.
- `docs/*/attempts`: the failed attempts, kept on purpose

## Limits

Simulation only. Nothing here has been compared with a real robot. Friction (0.6 static, 0.42 sliding) is a typical value for dry steel, not a measurement.

Built with the help of an AI assistant (Claude Code).
