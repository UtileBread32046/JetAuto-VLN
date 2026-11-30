# JetAuto URDF 导出（2026-11-22）

## 内容
| 文件/目录 | 说明 |
|---|---|
| `jetauto.urdf` | **展开后的纯 URDF**（可直接加载），16 link + 16 joint，12.6KB |
| `urdf_xacro_src/` | xacro 条件源文件（原样拷贝，未改动） |
| `meshes/` | 全部 mesh（7.2M），URDF 以 `package://jetauto_description/meshes/...` 引用 |

## 生成方式（可复现）
源: 容器内 `/home/ubuntu/ros2_ws/src/simulations/jetauto_description/urdf/jetauto.xacro`
（robot_state_publisher 运行时加载的就是它）

```bash
export LIDAR_TYPE=A1 MACHINE_TYPE=JetAuto DEPTH_CAMERA_TYPE=AstraPlus
xacro jetauto.xacro -o jetauto.urdf
```
环境变量即车端实际配置（A1 雷达 / JetAuto / AstraPlus 深度相机）。

## 独立加载提示
- ROS 里用：把 `urdf_xacro_src` + `meshes` 还原成一个叫 `jetauto_description` 的包即可原样解析。
- 非 ROS 工具（pybullet/Blender 等）：把 `jetauto.urdf` 里的 `package://jetauto_description/` 替换为本目录路径（`sed -i 's|package://jetauto_description/meshes|meshes|g' jetauto.urdf`）。
