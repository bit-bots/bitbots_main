Welcome to |project|'s documentation!
================================================

Description
-----------

|description|

Head IMU based camera orientation
---------------------------------

With the ``use_head_imu`` launch argument, the static camera calibration offset is replaced by the
``extrinsic_camera_with_imu_calibration`` node. For every head IMU message, it publishes the transform from
``camera_optical_frame_left_uncalibrated`` to the calibrated camera frame, so that the camera tilt relative to gravity
comes from the head IMU and the heading from the kinematic chain. Errors of the kinematic chain (joint offsets,
backlash, mounting tolerances) therefore no longer affect the tilt. The rotation between IMU and camera is taken from
the URDF and is not corrected.

.. toctree::
   :maxdepth: 2

   cppapi/library_root
   pyapi/modules


Indices and tables
==================

* :ref:`genindex`
* |modindex|
* :ref:`search`
