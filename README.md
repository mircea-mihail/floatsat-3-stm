# Floatsat control team 3 

This repository tracks the code written to control a floating satellite developed for the "Floatsat design lab" class at the University of Würzburg. The final performance of the satellite can be seen in the following youtube videos:
* Disturbance resistance: https://www.youtube.com/watch?v=LpC_H0GvhYE
* Final examination and feature display: https://www.youtube.com/watch?v=RN8eiBIspqw

The floatsat system is designed to help students understand basic satellite subsystems and develop and test attitude control algorithms for small satellites in an almost frictionless environment similar to space.

The floatsat consists of a mechanical structure containing the satellite subsystems, placed inside a hemisphere shell and floating within a spherical air bearing unit. Compressed air is supplied to the air bearing depending on the mass of the floating unit. A ground station computer is used to monitor and command the satellite.

### Goal of the project

The main focus of the project is attitude control: controlling the orientation of the floating satellite with respect to an inertial reference frame.

The challanges of the project involved:
* having to use open loop control for the spinning of the reaction wheels
* finding a reliable control algorithm for the whole assembly
* fitting and balancing the assembly in a transparent semi sphere
* obtaining the desired heading in a reasonable amount of time
* efficient management of the team as we were only allowed to work with the hardware 8 hours per week in designated time slots 

### The team
The team consisted of 6 students with different backgrounds managing the various aspects of the project. 

The project is divided into four main areas:

* **Mechanical:** Design and construction of a rigid, lightweight frame while maintaining an optimal centre of mass.
  **Responsible:** Nityam Sharma, Osman Ersoy

* **Electrical:** Understanding component documentation, ensuring correct electrical connections, and efficient cable management.
  **Responsible:** Mayank Nautiyal

* **Control and Embedded Programming:** Development and implementation of control algorithms, reading sensor data, commanding the motors, and communicating with the ground station.
  **Responsible:** Mircea-Mihail Ionescu

* **Ground Station Design:** Development of an intuitive user interface and a robust communication protocol between the ground station and satellite.
  **Responsible:** Jad Jihad Garti

* **Team Management and Software Operations:** Overall vision for the project, managing development, deployment, and documentation of the project software.
  **Responsible:** Mircea-Mihail Ionescu (Team Lead), Bence Bartho 

### Subsystems
For more information about the project and the rest of the subsystems you can read the final report, specifically chapter 2 of the documentation, provided in the **docs** directory.
