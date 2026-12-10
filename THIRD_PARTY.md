# Third-party sources
Navigation dependency: SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav, Apache-2.0.
Pinned commit: 5b3241f980d5cee2a51d86b030bb9a08bf0b123a.
config/navigation.yaml is derived from its pb2025_nav_bringup/config/reality/nav2_params.yaml.
Copyright 2025 Lihan Chen. Apache-2.0 license retained in LICENSE.
Other dependencies are fetched separately; retain their respective licenses.

Mid-360S bringup uses the official Livox ROS Driver2 and SDK2 separately from the older PolarBear driver submodule. Fixed source URLs and commits are recorded in deploy/industrial/mid360s-sources.repos; both source trees retain their LICENSE files in the build context and image. The upstream build.sh is not run because it removes workspace build/install directories; the image explicitly prepares package_ROS2.xml and invokes colcon in its own workspace. No claim is made that this official driver can replace the older navigation fork without interface adaptation.
