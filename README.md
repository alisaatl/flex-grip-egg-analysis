# Flex-Grip: Egg Grasp Analysis

## Project Overview
This is a Python-based math model created for our Flex-Grip robotics project. Our goal was to calculate the **safe motor torque window** for grabbing a boiled egg. 
If the torque is too low, the egg slips. If it is too high, the shell cracks. The model finds the "safe zone" between these two limits.

## The Core Physics
The squeeze force is calculated as: **Squeeze Force = Motor Torque / Lever Arm**. 
By changing `motor_torque` (line 93 in the code), we can simulate different grip strengths.

## Simulation Results (Look at the graph below)
Our model tested two scenarios:
1. **Upright Egg (Left):** Grabbing the egg by the sides (equator). 
2. **Sideways Egg (Right):** Grabbing the egg by the top and bottom (poles).

**The Result:** Grabbing the egg by the **sides is much safer** (safe torque window: 0.10–2.44 N·m). The shell on the sides acts like a strong arch.
Grabbing by the **poles is risky** (safe window: 0.12–0.14 N·m). The shell there is fragile, and the robot can easily crush it.

![Grasp Results](./Figure_1.png)

## Code
The full Python model is available in [egg_grasp_model.py](./egg_grasp_model.py).

## Real-World Limitations
* Our code uses a simplified 2D model with rigid fingers.
* Our real robot is a FANUC CRX-10iA. We use flexible Fin Ray-inspired fingers made of TPU.
* Because the TPU fingers are soft, they distribute the pressure better than rigid fingers. Therefore, the real safe torque window will be **wider** than the simulation.
* We will test the real robot starting from a low torque (0.2–0.3 N·m) to ensure the egg is not crushed.
