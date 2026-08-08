# Changelog

## [1.0.0]

- First public release.

### Update 2026-11-26 (same version)

- Camera assets now pass the NVIDIA Isaac Sim sensor asset validator: OmniSensorAPI and tick rate on both cameras (HighResolution 30 Hz, LongRange 50 Hz), a render product per camera, and a corrected IR emitter link. Prim names and paths are unchanged.
- ROS configuration: the published TF frame is now the camera's optical frame (+Z forward, +Y down; new `ToF_Camera/CameraFrame/optical_frame`), matching the axes of the depth, point cloud and camera_info. Previously the frame had the module's axes, so point clouds appeared rotated in a `world`-fixed RViz view.

### Update 2026-12-11 (same version)

- Camera assets (USB and GMSL): every part carries normals that match its faces, so all parts shade correctly in RTX.
- The hidden lens field-of-view helper shape is removed. The visible model and render products are unchanged.
- Both cameras (HighResolution and LongRange) are level with the module: image right is the module's +X and image up is its +Z (top), so depth and IR images come out upright when the module stands on its base. The ROS optical frame (`ToF_Camera/CameraFrame/optical_frame`) follows the same axes, so point clouds and TF place every point exactly where it was.
- Added semantic labels (camera class and Wikidata code on the root, a material label on every material), the +Y forward direction, `SimReady_Metadata`, and a nominal 1 g mass on the IMU rigid body.
- Nova Carter example (`examples/example2`): the four mounted cameras carry the same normals, helper-shape and label updates.
