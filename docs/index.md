---
layout: default
---

These pages document how the tools around a **Unitree G1** humanoid robot are set up in a lab hall. Each
page covers one setup: what the tool is, what was done, the commands, and the things that went wrong.
They are written for someone who has not used the tools before.

The pages describe setup and tools only. Experiment results are not part of them.

## Pages

| Setup | What it covers | Status |
|---|---|---|
| [Basics](basics.html) | **Start here.** LiDAR and its technologies, IMU, odometry, localisation and TF, explained from the sensor up | Done |
| [Navigation](navigation.html) | LiDAR, odometry and mapping with DLIO, localisation, Nav2, and the split between robot and server | Mapping done; localisation and Nav2 in progress |
| [Nav2, part by part](nav2.html) | What Nav2 consists of, how a goal flows through it, how its behaviour tree decides, and which parts we use | Explanation; simulation only |
| [Localisation with AMCL](amcl.html) | How Nav2's localiser finds the robot on a stored map, the settings, and what does not carry over to our robot | Simulation only |
| [A depth camera for the front](front-camera.html) | Adding the head's depth camera to Nav2's obstacle avoidance, because the LiDAR does not see straight ahead | Simulation only |
| [Simulation](simulation.html) | Isaac Lab on a GPU server: the control loop, a check run from start to finish, timing, sharing one graphics card, and MuJoCo as a second opinion | Done |
| [Digital twin](digital-twin.html) | From a LiDAR map to a scene in Isaac Lab and MuJoCo, and scanning one chair | Done, with limits listed on the page |
| [Hall twin in the browser](hall-twin.html) | Every tool behind the clean hall model: Blender build from measurements, photo matching, USD and collider check for Isaac, a three.js web viewer, and a G1 that walks on spoken or typed commands | Done; the robot is a browser animation only |
| [Voice](voice.html) | A spoken conversation in German: speech detection, wake phrase, speech-to-text, language model with retrieval and a safety check, text-to-speech, gestures | Running; measured parts listed on the page |
| [Accents](accents.html) | Which words tell German regions apart, read from a public pronunciation atlas: the 24 cleanest maps and a set of twelve words | Reading only, nothing built |

## Research

[How robots find their way indoors](https://wookkim1031.github.io/robot-navigation-research/): what companies and
researchers do for routes and waypoints, tight spaces, people, learned navigation and localisation, on one
page with sources.

## Ideas

[Idea bank](ideas.html): ideas for later projects with the robot and the simulated hall. Nothing there is
built yet.

All scripts are in the repository: [bin/](https://github.com/wookkim1031/g1-setup/tree/main/bin).

## Words used on every page

| Word | Meaning |
|---|---|
| **ROS 2** | A set of libraries that lets many small programs (nodes) work together to run a robot. They exchange messages on named streams called topics. The release used here is Humble, on Ubuntu 22.04. |
| **DDS** | The network layer underneath ROS 2. The G1 also publishes its sensors directly on DDS, so they can be read without ROS. |
| **Domain ID** | A number that keeps groups of DDS programs apart on one network. The G1 uses domain 0. Our own tools use other numbers so they never mix with the robot's traffic. |
| **Docker** | Packs a program with everything it needs into a container, so it runs the same on every PC. |
| **Onboard computer** | The computer inside the robot. Anything that must keep working when the wireless link drops has to run there. |
