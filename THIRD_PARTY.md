# Third-party sources
Navigation dependency: SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav, Apache-2.0.
Pinned commit: 5b3241f980d5cee2a51d86b030bb9a08bf0b123a.
config/navigation.yaml is derived from its pb2025_nav_bringup/config/reality/nav2_params.yaml.
Copyright 2025 Lihan Chen. Apache-2.0 license retained in LICENSE.
Other dependencies are fetched separately; retain their respective licenses.

Mid-360S bringup uses the official Livox ROS Driver2 and SDK2 separately from the older PolarBear driver submodule. Fixed source URLs and commits are recorded in deploy/industrial/mid360s-sources.repos; both source trees retain their LICENSE files in the build context and image. The upstream build.sh is not run because it removes workspace build/install directories; the image explicitly prepares package_ROS2.xml and invokes colcon in its own workspace. No claim is made that this official driver can replace the older navigation fork without interface adaptation.

The Point-LIO static bench image uses the PolarBear point_lio source at the commit recorded in deploy/industrial/pointlio-sources.repos, with its original license retained in the archived source and image. The bench parameter file is derived from the user's Raspberry Pi handoff snapshot; it is a test configuration and not a calibrated chassis model.

Tactical tree research sources and inspected revisions are documented in docs/战术任务树.md. The sentry_decision implementation and XML were written for this repository; no GPL TARS source was copied. Runtime dependency is the Humble behaviortree_cpp_v3 package; upstream PolarBear's BT.CPP v4 XML/plugins are not imported.

Real-robot localization uses selected FR-SLAM sources and configuration from
https://github.com/Fanxu2002/Robomaster_ws/tree/4ac3bd09932dbadc80577c14efd02a51653140a7/src/slam
under Apache-2.0 (see src/navigation/rm_fr_relocalization/LICENSE).
The standalone target, odometry adapter, status heartbeat and ROS configuration
are adapted for Point-LIO. Simulation retains its independent GICP baseline.
