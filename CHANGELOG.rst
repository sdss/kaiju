.. _kaiju-changelog:

Changelog
=========

* **Next release** Fix ``RobotGrid.target_array`` failing with NumPy 2. Relax the ``simplification`` requirement to ``>=0.7.14`` and build ``manylinux2014`` wheels to support older Linux systems such as CentOS 7. Remove ``sdss-coordio`` from the build requirements.

* **1.4.2** Unpin ``simplification`` and ``Shapely`` and allow them to use the latest versions. Added a workflow to build wheels for macOS and Linux on Python 3.10+. This should make Kaiju compatible with Python 3.10+.

* **1.4.0** Speedups for the MDP2 algorithm.  pathGenMDP now accepts a parameter nTries.  Minimum version of simplification increased'

* **1.3.1** Require ``shapely<2.0.0`` since that version seems to break ``descartes`` and some of the plotting.

* **1.3.0** Introduce MDP2 path generation strategy, tries iteratively to
solve paths.

* **1.2.3** Rework smoothing strategy.

* **1.2.2** Add APO/LCO specific versions for a ``robotGrid``.

* **1.2.1** Download libcoordio source files when building.

* **1.2.0** Implement dither method for robots. Add options to ``pathGenGreedy`` to exit early in case of deadlock and to allow path generation to start from an collided state. Add an option to explode a single robot at a time. Add GFA avoidance.  Modify API for robotGrid.isCollidedWithAssigned, and RobotGrid.wouldCollideWithAssigned, now returning info about GFAs.  Move collsion buffer out of RobotGrid to Robot (allows for unique collision buffer for each robot, fiducal, GFA).

* **1.1.0**  Add coordio dependency, implement handling for calibration offsets.

* **1.0.0**  Using Rick's new designReference file specifying locations of robots and fiducials.  Alpha zero modified to point the correct direction with respect to the hexagonal grid.

* **0.4.0**  Begining of version history.  Supporting varible sized hex grids, variable shaped beta arms, and no fiducials.  Skeleton docs building.  Pip/sdss installable.  07/15/2019.
