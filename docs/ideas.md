---
layout: default
title: Idea bank
---

[Back to all setups](index.html)

# Idea bank

Ideas for later projects with the **Unitree G1** and the simulated copy of our hall. Nothing on this page
is built or tested. Each entry says what the idea is, what already exists for it, what is missing, and a
small first step that would show whether it is worth more time.

Last updated: 22 November 2026.

| No. | Idea | Added | State |
|---|---|---|---|
| 1 | [The robot rearranges the room to match the simulation](#1-the-robot-rearranges-the-room-to-match-the-simulation) | 22 Nov 2026 | Idea only |
| 2 | [A photorealistic copy of the hall with Gaussian splatting](#2-a-photorealistic-copy-of-the-hall-with-gaussian-splatting) | 21 Nov 2026 | Idea only |

---

## 1. The robot rearranges the room to match the simulation

**The idea.** The simulated hall has the same layout as the real one. Someone moves the furniture in the
simulation, for example drags three chairs into a row for an event. The robot then walks through the
real hall and moves the real furniture until the room matches the new layout, without a person telling
it each step.

**What already exists**

- A simulated copy of the hall in which every piece of furniture is its own object with a position. See
  [Digital twin](digital-twin.html).
- Movable and fixed objects are already kept apart in that copy.
- Walking to a goal in the hall with Nav2. See [Navigation](navigation.html).

**What is missing**

| Missing part | Why it is needed |
|---|---|
| Comparing the two layouts | To get a list of jobs: which object has to go from where to where |
| Finding one specific object in the real hall | The robot has to know which real chair is the one that moved in the simulation |
| Pushing or carrying furniture | The robot has no skill for this yet. A chair on wheels can be pushed; a table cannot be moved by one G1 |
| Ordering the jobs | Moving one object can block the path to the next |
| Checking the result | After each move the robot has to look again and compare with the target |

**Open questions**

- Which objects can a G1 move at all? Probably only light ones and ones on wheels.
- How exact does a position have to be for the room to count as matching?
- What does the robot do when a person stands where an object should go?

**A small first step.** Only in simulation: move one wheeled chair by one metre in the layout and let a
program print the job "chair 4 from here to there". That tests the layout comparison without any robot
skill.

---

## 2. A photorealistic copy of the hall with Gaussian splatting

**The idea.** Film a walk through the hall and turn the video into a **Gaussian splat**, a 3D scene made of
many small coloured blobs that looks like the real room from any viewpoint. Put it over the simulated
hall, so that the simulated robot's camera sees nearly what the real camera sees.

**What already exists**

- The simulated hall, built from a LiDAR point cloud. It has the right shapes and distances but looks like
  grey boxes. See [Digital twin](digital-twin.html).

**What each method is good for**

| | LiDAR point cloud | Gaussian splat |
|---|---|---|
| Sensor | LiDAR | Camera video |
| Gives | Exact distances and shapes | Realistic appearance |
| Good for | Collisions, maps, localisation | Simulated camera images |
| Weak at | Colour and texture | Geometry: nothing to stand on or bump into |

The two fit together. The point cloud keeps doing the geometry and the splat is laid over it for the
looks.

**What is missing**

| Missing part | Why it is needed |
|---|---|
| A video of the empty hall | People and moved chairs get baked into the splat |
| Lining the splat up with the LiDAR copy | Otherwise the robot sees a chair in one place and collides with it in another |
| Showing the splat inside the simulator | Which simulator version does this well still has to be checked |

**Open questions**

- A splat is a frozen picture of one moment. How is it updated when furniture moves? This is where it
  meets idea 1: a room whose layout changes needs objects that can be moved one by one, in the picture
  too.

**A small first step.** One corner of the hall, a two-minute video, one splat. That shows how good it
looks before any work goes into the simulator.
