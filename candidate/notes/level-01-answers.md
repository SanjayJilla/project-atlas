# Level 1 Answers

**1. Language & Routing Approach**
I chose Python, run through `AtlasClient` with `"mode": "command"` in `atlas.config.json`. The controller reads the object, destination and obstacle data live from `scanEnvironment` and `getObjectPose`, with no hardcoded coordinates. For routing, it generates candidate routes (direct paths at several cruise heights, then routes through side via-points) and tests each in 5 cm steps using `solveIK` and `checkCollision`. It moves only along the first route the simulator reports as collision-free, and retries with smaller safety margins and lower hover heights if none is found.

**2. Physical Limits & Swept Collisions**
The most important rule was swept collision checking. It covers every arm link, the gripper and the carried box, so a path that looks clear for the gripper tip can still fail because a link hits an obstacle. That is why I used the simulator's own `checkCollision` on joint segments instead of only checking the tip position. The safe release height (under 45 mm above the surface) also mattered, because my first version released at 50 mm and caused a constraint violation. I fixed it by treating `destination.position` as the object's resting center and releasing 10 mm above that.

**3. Fault & Uncertainty Recovery**
To handle bounded sensor noise, the controller averages 5 `getObjectPose` readings before each grasp, and uses a circular mean for yaw. For `GRIPPER_SLIP_FAULT`, it calls `inspectGripper` after closing and again after lifting. If the object is not held, it opens the gripper, re-reads the object's current pose and retries the whole grasp, up to 4 times. I found the fault behavior by reading the error codes in the docs and the execution log.

**4. Custom Scenario & Verification**
I added a custom scenario, `candidate/experiments/inner_block_yaw.json`, which is a copy of `obstacle_inner_block` with the module's yaw and position changed. I used it to check that my controller reads the object pose live instead of relying on the numbers from the public scenarios.

A layout that could still break my solution is a very tight corridor or an overhead shelf above the module. My planner only approaches from above and tries a limited set of via-points, so it has no sideways grasp and would report that no collision-free route exists.

One thing I verified myself instead of trusting the AI is the release height. My first version released at 50 mm and got `UNSAFE_DROP_HEIGHT`. I read the execution log and the scenario data, and saw that `destination.position` is the object's resting center, not the surface, and that the drop is measured from the object's bottom. I fixed it by releasing 10 mm above the surface, and I confirmed it with `npm run validate -- --level 1`, not just single runs. I also printed the IK and collision debug lines to see why the route failed in the rack scenario, instead of guessing.