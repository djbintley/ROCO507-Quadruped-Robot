# R4 MuJoCo simulation

An interactive MuJoCo test-drive viewer and 16-trial validation suite for the R4 quadruped. It runs entirely in software and sends no commands to the physical robot.

## Setup and launch

Tested with CPython 3.12 (x64) on Windows:

```powershell
pip install -r simulation/requirements.txt
python simulation/test_drive.py
```

Click the simulator window to give it keyboard focus. The blue lip on the tray marks the front. Runtime helper modules imported from earlier simulator iterations live in [`support/`](support/README.md).

## Keyboard controls

| Keys | Action |
|---|---|
| W / S, A / D, Q / E | Forward / back, strafe left / right, turn left / right |
| 1 / 2 | Select four-beat crawl or diagonal trot |
| P / O | Rise and enable servo outputs, or fold and switch outputs off |
| H | Brace on three feet and wave the front-left paw twice |
| Tab / B | Select the corner and the inward or outward shin fold for the next knee fixture |
| F3 then K | Place the selected knee on the floor, then run its recovery |
| F4 then R | Place the robot fully inverted, then try the paired-leg roll |
| F5 then U | Set up at the foot of the staircase, then climb to the top landing |
| F6 then J | Start on the top landing, then back down the stairs |
| F1 / F2 | Place the robot standing on level ground or parked with outputs off |
| X / Backspace | Request a stand from the current pose, or reset the selected fixture |
| Space, C, drag / wheel, Esc | Pause, show collision shapes, orbit / zoom, close |

The function keys set up a test; the letter keys run it from its present pose. After F5 the viewer holds the settled starting pose until you press U or give a drive command. Press F5 again to repeat the measured approach after driving. During a routine the chassis moves through gravity, contacts and joint torques alone.

## Measured behaviour (simulation results)

All figures below are **MuJoCo simulation measurements** (stair climbing, descent, and self-righting have not been run on the physical robot):

- The chassis rises from 59 to 299 mm. Parking returns it to 59 mm and zeros all twelve motor outputs. During hello the front-left paw clears the ground by 69 mm and the yaw sweeps 46° with the other three feet in contact.
- In eight seconds on flat ground the crawl travels 0.321 m forwards and the trot 0.986 m. The trot drifts about 83 mm to the right during this trial.
- All eight knee fixtures start with the selected knee housing on the ground and return to a stable four-foot stance. For the inward fold, the robot straightens the grounded shin, transfers weight and then pushes with the opposite corner.
- From fully upside down, the side pairs rock and catch the body, then return to standing. The chassis moved approximately 0.45 m sideways during the simulated roll.
- Backwards descent reaches the bottom landing. Each paw touches every horizontal tread in order. Maximum chassis tilt is 42.6°.
- Uphill, each paw touches treads one, two and three in order. The top landing is 510 mm above the floor. The climb plays 83.36 seconds of joint targets (`ascent_targets.npz`), then rises to its normal stance. Peak chassis tilt was 60.23°. The robot finished level and held stable four-foot support for the final 5.76 seconds of the 91.36-second trial. It reached the simulated servo torque cap of 1.079 Nm.

The staircase has three 170 mm rises, 280 mm goings and a 1.20 m width, falling within England's general-access stair guidance ([Approved Document K, Table 1.1](https://assets.publishing.service.gov.uk/government/uploads/system/uploads/attachment_data/file/996860/Approved_Document_K.pdf)).

## Model and validation

The CAD assembly supplies all twelve joint frames (`scene.xml` and STL meshes in `assets/`). Pitch-to-knee and knee-to-foot are both 130 mm, with the yaw-to-pitch offset 65 mm outward and 42 mm down. The dry mass estimate is 1.985 kg. The servo approximation uses the 6 V MG996R torque–speed curve and a 1.079 Nm torque cap. The physics step is 2 ms and the controller updates every 20 ms.

The uphill fixture adds convex hulls of the CAD meshes to the tread contacts. The greatest simulated penetration into a tread was 2.46 mm across all physics steps, within the 2.50 mm test threshold. Cable drag, loaded PETG deflection, motor torque margin, and physical stair performance are not modelled.

To rerun the 16 automated trials and **overwrite** [results.json](results.json):

```powershell
python simulation/validate.py
```

The report records initial and final poses, torque, tilt, stable support, and horizontal tread contacts, and exits non-zero if any trial fails.
