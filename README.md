# Visual Stabilisation of a Flexible Robotic Endoscope (ILY® robot) – *in progress*

Final-year engineering project (PFE), Polytech Montpellier (MEA5, robotics), 2026–2027.
Industrial project with **STERLAB**, around the teleoperated medical robot **ILY®** used for kidney-stone surgery through natural pathways.

## The problem
During surgery, the patient's **breathing moves the kidney and the stone**. The surgeon has to keep correcting the flexible camera by hand to keep the target in view, which adds a lot of mental load.
The aim of the project is to **automatically compensate for this motion** and keep the target stable in the image.

## Approach
1. **Kinematic model** of the robot: insertion of the tube, rotation φ, and bending θ of the flexible section (constant-curvature model).
2. **Inverse model**: from a target point, compute the insertion, rotation and bending needed. If the target is out of reach of the flexible section alone, the tube is inserted first.
3. **Simulation in CoppeliaSim**: the endoscope is modelled as 20 small segments, and MATLAB / Python drive it through the ZMQ remote API.
4. **Teleoperation** with a keyboard or a gamepad.
5. **Breathing compensation**: a target moving periodically like an organ, which the camera must follow.

<p align="center">
  <img src="images/endoscope_model.png" width="45%" alt="Constant-curvature model of the flexible endoscope">
</p>

## Progress
- [x] Forward and inverse kinematic model of the flexible section (MATLAB)
- [x] Full strategy: tube insertion + flexible section
- [x] CoppeliaSim simulation, inverse model checked on the simulated robot (tip-to-target error)
- [x] Joint-space teleoperation with keyboard and gamepad (Python, pygame)
- [x] Simulation scene with a "breathing" target
- [ ] Cartesian control of the camera tip
- [ ] Breathing compensation algorithm
- [ ] Tests on the real ILY robot

## Repository structure
```
MatLab/
  endoscope.m            3D inverse model + workspace limits
  endoscope_complet.m    tube insertion + flexible section strategy
  endocoppelia.m         drives the CoppeliaSim model (insertion, rotation, bending)
  testMGI_G_D.m          check of the inverse / forward models
pyton/
  control.py             keyboard teleoperation in CoppeliaSim
  controller.py          gamepad teleoperation in CoppeliaSim
Coppelia/
  endoscopebreath*.ttt   CoppeliaSim scenes (endoscope + breathing target)
```

## Tools
MATLAB · Python (pygame) · CoppeliaSim (ZMQ remote API) · robot kinematics
