# URDF robots under physics

Load a URDF (or xacro) robot and press **Simulate** in the bar at the top of the
view. The robot then runs under MuJoCo: it drops onto the ground plane, and the
joint sliders become motor targets. Turning both wheel sliders of
`werobot_rover.urdf` by half a turn rolls the rover forward on the floor;
turning only one wheel turns it. **Pause** freezes it where it is, **Reset**
puts it and the sliders back where they were when you pressed Simulate, and
dragging a link with the mouse while it runs pushes the robot.

Before this change the Simulate bar only appeared for MJCF files, so URDF
robots never ran under physics.

## How the URDF is simulated

`src/physics/URDFToMJCF.js` turns the URDF into a MuJoCo scene, and
`src/physics/URDFPhysicsSession.js` runs it and moves the URDF model the viewer
already shows, so meshes, colours and the problems overlay stay as they are.

| URDF | MuJoCo |
| --- | --- |
| link | body with the same name, its `<inertial>` and its `<collision>` shapes (visuals are not needed) |
| root link | free to move on the floor; a root link named `world` keeps the robot fixed in place |
| `revolute`, `continuous`, `prismatic` joint | hinge or slide joint with the URDF limits, damping and friction |
| `fixed` joint | child body welded to its parent |
| `floating`, `planar` joint | simulated as fixed (a warning is logged) |
| `<mimic>` | equality constraint, no motor |
| `<limit effort velocity>` | motor torque or force limit, and the fastest the servo moves the joint |
| `<gazebo reference="link"><mu1>` | friction of that link's collision shapes |
| STL or OBJ collision mesh | mesh (text STL files are converted to binary for MuJoCo) |
| other collision mesh, e.g. `.dae` | box around the loaded mesh (a warning is logged) |

Like Gazebo's default, links collide with the floor but not with each other.

Each moving joint gets a velocity motor limited to the URDF effort. Every
physics step the servo in `src/physics/JointServo.js` asks it for a speed of
5 × (target − position), capped at the URDF velocity limit. A joint with no
effort or velocity limit gets 100 N·m (or N) and 10 rad/s (or m/s).

The floor is placed at the viewer's ground plane, which the viewer puts at the
robot's lowest point when it loads, and gravity points down whatever the
up-axis setting is.

## Tests

`tests/physics/urdf-physics.test.js` runs the real MuJoCo WebAssembly build in
Node: the rover rests on the floor, rolls about 0.16 m forward when both wheel
sliders go to π (0.19 m would mean no wheel slip; its 2 N·m motors spin the
wheels a little as it starts), turns when one wheel goes the other way, resets,
can be pushed, and puts the URDF model back when the simulation is cleared.
