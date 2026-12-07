# Flex-Grip: Egg Grasp Analysis

## What this is
A simple math model to find the safe motor torque for grabbing a boiled egg.
Below the safe window — the egg slips. Above — it cracks. Between — safe.

## The key idea
Squeeze force = motor torque / lever arm.
To change the squeeze force, change `motor_torque` (line 93 in the code).

## Main conclusion
Grabbing the poles is safer than grabbing the sides.
The shell there is stronger.

## Code
The full model is in the file [egg_grasp_model.py](./egg_grasp_model.py)
