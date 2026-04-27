### CS 378: Automated Planning for Robots
# HW 4: Task and Motion Planning
### Spring 2026
### Lecturer: Erez Karpas
### TA: Talal Ayman

In this homework assignment you will adapt the planning problem from HW1 to include continuous motions through a map, by modeling the problem as a task and motion planning problem.

Unfortunately, support for task and motion planners in the Unified Planning Framework is still fragile, so you will only model the problem without solving it. You can follow the tutorial at

[https://unified-planning.readthedocs.io/en/latest/notebooks/14-task-and-motion-planning.html](https://unified-planning.readthedocs.io/en/latest/notebooks/14-task-and-motion-planning.html) to see how to model task and motion planning in Unified Planning Framework.

You can use the map found here
[https://github.com/aiplan4eu/unified-planning/tree/master/docs/notebooks/maps](https://github.com/aiplan4eu/unified-planning/tree/master/docs/notebooks/maps) as your map, with the code in the notebook. There is no need to change the robot's motion model or the coordinates - simply modify your submission from HW1 and connect the movement actions to the map.

You should submit code which generate a UPF Problem object - that will guarantee a grade of A.

### Submission

Submit a Jupyter notebook named `hw4_lastname1_lastname2.ipynb` (e.g., `hw4_smith_jones.ipynb` for a pair, or `hw4_smith.ipynb` for an individual).

Your notebook should:
- Include your name(s) at the top
- Contain all code needed to construct the UPF Problem object
- Run top-to-bottom without errors

### Grading

This assignment is graded on effort. A notebook that produces a valid UPF Problem object is guaranteed an A. Partial credit is available for incomplete submissions that demonstrate understanding of TAMP concepts.
