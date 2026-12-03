# The task

The robot has to climb stairs and the larger slopes you can see in the images, and still see obstacles.
The current ground segmentation does not manage that. Your job:

1. **Present a way to do ground segmentation / traversability estimation with the sensor data in this bag**
   (lidar, one camera, odometry with attitude). Explain the approach, what it assumes, and where it breaks.
2. **Show it working on the bag.** Whatever you can get running counts: ground and obstacle clouds,
   a traversability or height grid, a plot. Compare it with the baseline topics.
3. **Come up with one or more metrics that tell whether the behaviour improved**, and report them for your
   approach and for the baseline on this bag. There is no labelled ground truth: say what each metric measures,
   what it cannot see, and how it could be fooled. Both parts of the goal count, so a metric
   that only rewards finding more ground (or only more obstacles) is not enough.
4. **Name other scenarios where your approach would be better** than the current one, and where it would be worse.

## What to keep in mind

- A staircase and a wall are both steep surfaces in a lidar scan. A curb, a ramp and a low obstacle sit between them.
  A good answer says how it tells them apart.
- Tuned thresholds on one run are not a method. Say what generalises and what is tuned.
- The robot is moving and tilting while it scans (see the notes in the README). Consider what a scan taken mid-stride looks like.
- Compute budget: this runs on a small onboard computer next to other jobs. Say what yours costs.
- Output has to be usable by a planner. Say what you would publish, in which frame, and how stale it may get.
- Tell us what you would do next with another day, and what you would add to the metrics once you had labels or more runs.

You may use any library or approach (classical geometry, learning, fusion with the camera). You do not need to
finish; a clear, honest partial result with its limits explained is better than a polished one that hides them.
