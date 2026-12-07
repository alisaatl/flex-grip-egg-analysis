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

## What does this picture mean? (Simple explanation)

Imagine you are trying to hold a boiled egg. 
*   **The orange oval** is the egg.
*   **The blue and orange lines** are the robot's fingers.
*   **The red arrows** show how hard the fingers squeeze the egg.

**Left Picture (Egg is standing up):**
The robot grabs the egg by its sides. The shell on the sides is very strong (like an arch). The robot has a big "safe zone" for squeezing (from 0.10 to 2.44). It won't break the egg.

**Right Picture (Egg is lying down):**
The robot grabs the egg by its top and bottom. The shell here is very thin and fragile. The robot's "safe zone" is very narrow (only 0.12 to 0.14). If it squeezes just a little bit harder, the egg will crack.

**The Main Conclusion:**
**Never grab an egg from the top and bottom. Always grab it from the sides.** Our code proved this with math.

![Grasp Results](./Figure_1.png)
