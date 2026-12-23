# ASTER Humanoid · R2 + H01

[**▶ Watch the 16-second demo**](https://bally65.github.io/aster-humanoid/demo/) · [Explore in 3D](https://bally65.github.io/aster-humanoid/) · [繁體中文](../README.md) · [Download the full kit](https://github.com/bally65/aster-humanoid/releases/download/v0.1.0/ASTER-R2-H01-Full.zip)

Watch ASTER wave, then see how two forearm actuators move the wrist and a four-bar linkage lifts the forefoot. Newton simulates 31 joints on R2 without a payload. The fixed H01 head and neck are shown for fit only.

https://github.com/user-attachments/assets/c6333a5a-61ad-4434-b821-0e28795e67c3

[Original MP4](https://bally65.github.io/aster-humanoid/demo/ASTER-Open-Source-EN.mp4) · [Design walkthrough](workflow.md) · [Evidence](validation.md) · [Licences](../LICENSE)

## R2 frame and H01 head

ASTER is an experimental, 1.70 m, motor-first mechanical design. The frame grows from mount faces and joint axes. The design includes a forearm-driven wrist, a five-finger hand, parallel ankle linkages, a driven forefoot, an onboard computer bay, a pelvic battery drawer and a fixed metal head. The right side is a mirrored packaging study. No robot has been manufactured, powered, load-tested or certified.

![Front, rear and upper-body views from the same assembly](assembly.jpg)

[Offline viewer](https://github.com/bally65/aster-humanoid/releases/download/v0.1.0/ASTER.html) · [Skill](https://github.com/bally65/aster-humanoid/releases/download/v0.1.0/ASTER-Skill.zip) · [Release and checksums](https://github.com/bally65/aster-humanoid/releases/tag/v0.1.0)

The full kit contains the editable sources, four STEP and GLB assemblies, an R2 OpenUSD scene, verification data and the Skill. For a quick tour, search for `M13F` in the inspector. Follow the receiving part to `M16P`.

## Quick start

Use a fresh Python 3.12 environment in the project root. For a small articulated example, build the 47-piece left foot. Each build writes a new subdirectory. Change `--out` for another run.

```sh
python -m pip install -r requirements.txt
python -m unittest discover -s tests -v
python tools/build.py foot
python tools/verify.py build/foot
python tools/mesh.py build/foot
```

The STEP uses millimetres, with +X to the robot's left, −Y forward and +Z up. The GLB uses metres with +Y up. Look up pin `M13F` and its receiver `M16P` in the exported CSV files. For the complete model and offline viewer, run the following in the same folder. Node.js 24 was used for packaging.

```sh
python tools/build.py full
python tools/verify.py build/full
python tools/fit.py build/full
python tools/arm_load.py build/full
python tools/mesh.py build/full
npm ci --prefix viewer --ignore-scripts
node viewer/validate.mjs build/full
python viewer/pack.py build/full build/ASTER.html
```

The offline inspector includes all geometry. It uses no remote textures or server. You can isolate parts, look up fasteners and jump to their receivers. The assembly includes 1,466 separate solids, 641 screw and shoulder-pin records and 102 routed sleeves or tendons. The 4,266 nominal bounding-box candidates in [the neutral fit check](../checks/full/fit.json) had no detected overlap above 0.00001 mm³. This does not establish swept clearance, retention or structural safety.

## Independent numerical studies

Use a separate Python environment for physics. Run the following commands from the repository root after generating the full assembly.

```sh
python -m pip install -r sim/requirements.txt
python sim/run.py verify
python sim/run.py all --device cpu --out build/newton
python tools/closure.py build/full build/newton
python sim/usd.py build/full --out build/usd
```

Three original 6-second reference tapes use a 31-axis free-base R2 model with simplified foot contact, no self-collision and no payload. The model includes mass allowances and weighs about 34.58 kg. The full CAD inventory sums to 30.44 kg, including a fixed, 0.699 kg head and neck. R2 has a 1.6 kg placeholder for head and sensors. Its dynamics do not use the actual H01 inertia. Replacing geometry does not regenerate the physics model or input tapes. The passive USD scene was read back in Newton CPU. Isaac Sim was not run.

For the [hip comparison](../checks/fea/right-hip.csv), install `hardware/analysis/requirements.txt` in the **CAD** environment, then run `python hardware/analysis/hip_test.py --sizes 2.2 1.7 1.3 1.0`. The three variants share one archived, 2,000-sample wrench history. Only Rev2 is installed in the full model.

For the [arm screen](../checks/full/arm-load.json), the fixed-pelvis model assumes a centred 20 mm cylindrical handle. At friction coefficient 0.5 and 75° forearm rotation it gives approximately 4.06 kg at 90° elbow flexion and 2.83 kg at horizontal extension. At 70° shoulder abduction, the empty arm already exceeds the derated shoulder torque. These are static estimates. No payload rating, physical speed record or durability claim is made.

The [planning worksheet](../checks/cost.json) retains historical estimates. The current partial whole-body subtotal including a 10% allowance is TWD 497,688, above the TWD 300,000 target. There are 13 unpriced changes. The TWD 96,941 arm-and-fixture subtotal still has two outstanding changes. The budgets overlap.

## Skill and scope

The [Codex Skill](../skills/aster-humanoid/SKILL.md) includes a standalone, standard-library [screening calculator](../skills/aster-humanoid/scripts/screen.py). The original software tools, Skill and written guides use [MIT](../LICENSES/MIT.txt). The hardware design, geometry-defining Python, engineering data, model exports and embedded mechanical assets use [CERN-OHL-P-2.0](../LICENSES/CERN-OHL-P-2.0.txt). See the [component map](../LICENSE) and [scope](scope.md). Third-party characters, personal data, vendor CAD, firmware, wiring schematics and motion-capture media are excluded. Patent clearance, electrical design, risk assessment and production tolerancing remain open.
