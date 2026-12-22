# autoware_perception_launch

Shared perception launch library. The system component launchers live in the product layer (`autoware_launch/launch/components/component_perception.launch.xml` for the lidar pipeline and `component_traffic_light.launch.xml` for traffic light recognition); this package hosts the perception feature launchers they combine:

```bash
launch/
├── common/                        # shared preprocess feature launchers (pointcloud downsample)
├── object_recognition/
│   ├── object_recognition_<mode>.launch.xml  # detection + tracking + prediction per sensor mode
│   ├── detection/
│   │   ├── detector/              # detectors
│   │   ├── filter/                # filters
│   │   └── merger/                # detection-side serial merger (used by the camera_lidar_radar_serial launcher)
│   └── prediction/
├── obstacle_segmentation/
├── occupancy_grid_map/
└── traffic_light_recognition/
design/module/                     # Autoware System Designer modules; same subtree as launch/
├── object_recognition/
├── obstacle_segmentation/
├── occupancy_grid_map/
└── traffic_light_recognition/
```

## Launch files

- `object_recognition/object_recognition_<mode>.launch.xml` — one feature launcher per sensor mode (`camera`, `lidar`, `lidar_ptv3`, `lidar_radar`, `camera_lidar_radar`, `camera_lidar_radar_serial`); hosts the detection stage inline together with the tracker and prediction, and pushes their module namespaces. Camera and radar input topics default to their absolute sensing paths (`/sensing/camera/cameraN/...`, `/sensing/radar/detected_objects`), so callers override only what differs. Most modes wire the multi-channel tracker to the detector outputs; `camera_lidar_radar_serial` instead merges the detectors in the detection stage (optionally regenerating detections through detection-by-tracker), tracks the single merged `detected_objects` channel, and joins radar tracked objects at the decorative tracker merger. `camera` tracks externally published camera-only detections and can also run the camera VRU detector.
- The clustering backend is file selection, not a flag: `lidar` runs rule-based euclidean clustering off the obstacle segmentation cloud, while `lidar_ptv3` and `lidar_radar` cluster the PTv3 semantic-segmentation cloud and drop the pointcloud map filter and the object validator that only the rule-based pipeline uses. Both feed their cluster objects to the tracker on the `lidar_clustering` channel.
- `object_recognition/detection/{detector,filter}/` — single-purpose launchers wired together by the object-recognition launchers. `merger/camera_lidar_merger.launch.xml` chains the detection-side object mergers for the `camera_lidar_radar_serial` launcher.
- `obstacle_segmentation/ground_segmentation_<backend>.launch.xml` — ground removal backends (`rule_based`, `rule_based_cuda`, `ml`); backend selection is file selection. `ground_segmentation_{additional_lidars,ransac}.launch.xml` fold extra lidars into the obstacle stream for kits that carry them.
- `occupancy_grid_map/`, `common/`, `traffic_light_recognition/` — feature launchers included directly by the system components.

## External camera-only detections

`object_recognition_camera.launch.xml` does not start a BEV detector. The vehicle or application starts its own detector, which publishes `autoware_perception_msgs/msg/DetectedObjects`. These arguments connect it to the tracker:

| Argument                    | Default in `camera`                                            | Purpose                                              |
| --------------------------- | -------------------------------------------------------------- | ---------------------------------------------------- |
| `use_camera_only_detection` | `true`                                                         | Track the external detections                        |
| `input/camera_only/objects` | `/perception/object_recognition/detection/camera_only/objects` | Topic of the external detections                     |
| `input/camera_only/channel` | `camera_streampetr`                                            | Tracker channel from the `input_channels` parameters |

`object_recognition_camera_lidar_radar.launch.xml` has the same arguments, but `use_camera_only_detection` defaults to `false` there. If both `use_camera_only_detection` and `use_camera_vru_detector` are `false`, the `camera` launcher stops with an error because the tracker has no input.

These arguments replace `use_camera_bev_detector`, which started BEVDet. If you used `use_camera_bev_detector:=true` or its default, start the detector separately:

```bash
ros2 launch autoware_tensorrt_bevdet camera_bev_detector.launch.xml
```

If you used `use_camera_bev_detector:=false`, set `use_camera_only_detection:=false` and `use_camera_vru_detector:=true` instead. The old launcher also started without any detection input, but the new one stops. The launch system does not report the old argument, so remove it from your launch files. The `camera` launcher no longer has the `input/cameraN/image` arguments. Set them on the detector.

## Namespace and container addressing

Callers own the namespaces: the system component pushes `perception` and `object_recognition`; `object_recognition_<mode>.launch.xml` pushes `detection`/`tracking`/`prediction`. The object-recognition launchers address their internal topics through the fixed `/perception/object_recognition` namespace. Composable nodes load into the shared pointcloud container, whose name is exposed as `pointcloud_container_name` and aliased to the `node/pointcloud_container` argument of the detector launchers.

## Config

Parameter files are resolved from a `config/` tree addressed through the `perception_config_pkg` argument, which defaults to `autoware_perception_config`. A product can relocate the whole tree by setting `perception_config_pkg` once at its entry point — the launch configuration propagates through every include — but it must then ship the same `config/` layout. Products that differ in only a few files instead override the corresponding `*_param_path` arguments, which every feature launcher declares with a default:

```xml
<include file="$(find-pkg-share autoware_perception_launch)/launch/object_recognition/object_recognition_lidar.launch.xml">
  <arg name="perception_config_pkg" value="my_perception_config"/>
  <arg name="FOO_NODE_param_path" value="..."/>
</include>
```

`component_perception.launch.xml`, `component_traffic_light.launch.xml` and `planning_simulator/perception_simulation.launch.xml` each declare `perception_config_pkg`, so a product switches the tree at the component it launches.

The `launch/` tree is the interface downstream distributions adopt as-is; only `package.xml`, `CMakeLists.txt`, `README.md`, and changelogs stay package-local. Keep changes to this tree folder-merge compatible.

## Package Dependencies

Please see `<exec_depend>` in `package.xml`.
