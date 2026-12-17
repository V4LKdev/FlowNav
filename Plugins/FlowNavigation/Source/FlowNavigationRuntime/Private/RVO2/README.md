RVO2 v2.0.2 at commit c96a6ec8328492bae0721e59774026a119a60b4a.
The sources come from the existing Flow Navigation pin. See LICENSE.
https://github.com/snape/RVO2/tree/c96a6ec8328492bae0721e59774026a119a60b4a

Moving bodies share avoidance corrections according to disc area. A moving
body takes full responsibility when the other body is immovable. If the
requested velocity predicts a collision, the solver compares the two tangents
around the obstructing body using nearby measured velocities. The reciprocal
constraints and terrain velocity bounds still apply to the chosen velocity.
Coincident discs use opposite deterministic normals.

When nearby bodies request the same change in velocity, their reciprocal
constraints translate together. The common change comes from the two locally
requested velocities, their terrain limits and their measured motion.
For differently sized discs, the larger disc's terrain-limited intended
velocity also contributes to the prediction. This lets a smaller neighbour
respond while an approaching larger disc is temporarily slow.

Oncoming traffic uses each body's local field direction and its downstream
goal to distinguish a crossing from two streams merging at an opening.
Nearby discs and their terrain bounds determine whether there is space to
pass. After the parallel ORCA solves, `VelocityContacts.cpp` projects
conflicting one-step velocities against the contact normals within each
connected group. The Unreal adapter checks the resulting paths against the
terrain and swept physical discs before committing movement.
