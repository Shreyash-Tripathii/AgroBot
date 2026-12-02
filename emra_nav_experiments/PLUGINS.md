## The three plugins, in plain words

**EMRA-L (localizer, replaces AMCL).** It takes one 360-degree scan while the robot stands still and scores a candidate
pose by how well the scan's end points land on walls of the map (a likelihood field). It first scores a grid of poses
over all free space, refines the 16 best distinct ones with EMRA, runs one more EMRA search over the whole map, polishes
the leading candidates and accepts the best one only if its score is high enough and clearly better than the best
different pose; otherwise it reports the scan as ambiguous and tries again with a new scan. While driving it predicts the
pose from odometry and corrects it with a small EMRA search around the prediction, with a penalty for straying from
odometry. A match is weak when it scores clearly below what this map normally scores; when five of the last eight are
weak it declares itself lost and searches globally again, without moving the robot.

**EMRA-S (path smoother).** It takes the planner's path, places the control points of a cubic B-spline along it and lets
EMRA move them to make the path shorter, smoother and better centred between obstacles. Collision freedom is a hard
constraint. Only candidates that pass an exact footprint check may be returned; if none is better than the input, the
input path is returned unchanged.

**EMRA-C (local controller).** Twenty times a second it searches for the speed and turn-rate profile of the next two
seconds that follows the plan best: stay close to the path and aligned with it, make progress along it, keep away from
obstacles and avoid jerky changes, with collision as a hard constraint. The previous solution shifted in time is the
starting point. It slows down before bends, has a gentle escape mode when the robot already stands too close to an
obstacle, and stops (letting Nav2's recoveries act) when no safe motion exists.
