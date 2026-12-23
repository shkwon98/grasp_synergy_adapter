^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package grasp_synergy_adapter
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.2.1 (2026-12-23)
------------------
* Distinguish missing, future-dated, stale and invalid controller states
  in topic and action diagnostics. Report signed state age in milliseconds
  for timestamp failures. Command acceptance rules are unchanged.

0.2.0 (2026-12-22)
------------------
* Fix intermittent rejection of the next action immediately after a result.
  Unconfirmed cancellation still blocks all grasp commands.
* Add the optional start_state_source parameter for topic and action commands.
  The default remains feedback. Select output for last-command interpolation.

0.1.0 (2026-09-18)
------------------
* Discover grasp and knot names from profile parameters and sort knots by coordinate.
  Migration: remove ``grasp_names`` and ``knot_names`` from existing YAML files;
  all profiles under ``grasps`` are now loaded.
* Add configurable grasp profiles with piecewise-linear synergy knots.
* Expose standard JointTrajectory and FollowJointTrajectory endpoints per grasp.
* Forward commands to a remappable downstream JointTrajectoryController.
* Relay normalized action feedback, results, and cancellation.
* Contributors: Sunghyun Kwon
