- 静止时扫描匹配会"棘轮爬移"——正常收敛现象，别慌

### 17. cmd_vel 只能有一个主人
- web 键盘控常发零速会跟 nav2 打架（车一抽一抽）→ 改成"有按键才发"
- 心跳/断连自动停车是特性：导航时**保持页面开着**，锁屏=急停

---

## 七、SLAM 方案横向对比（2026-11-12 实测，统一驾驶动作）

| 方案 | 贴墙率 | 孤立噪点 | CPU | 覆盖 | 备注 |
|---|---|---|---|---|---|
| slam_toolbox sync（原配置） | 94% | 9 (3%) | 7% | 77m² | 基线 |
| **slam_toolbox async + 调优** | **94%** | **14 (2%)** | **7.5%** | **128m²** | **胜出，已设为网页按钮默认** |
| cartographer 2D | 没测成* | 6 (0%) | 36% | 150m² | 噪点最少、墙最实、CPU×5 |
| rtabmap 纯雷达 | 放弃 | - | - | - | 新进程订不上数据（DDS锁），且lidar-only非其主场 |

*carto 贴墙率因 SHM 端口锁未采到。调优要点：async 换 sync（CPU 抖动宽容）、map_update_interval 0.2→1.0（原值全图 5Hz 重发是 CPU 大户）、max_laser_range 12→8（砍玻璃远距乱反射）、travel 0.1→0.15。carto 配置存 `~/diag_tools/carto_cfg/`（要用就 `ros2 launch ~/diag_tools/cartographer_slam.launch.py`）。

**"DDS 订阅抽奖"真凶实锤**：不是随机——是 kill -9 死进程留下的 **SHM 端口文件锁**（`RTPS_TRANSPORT_SHM Error: Failed init_port ... open_and_lock_file failed`），新参与者建立订阅时撞锁失败。老药方不变：全停→清 SHM→按序重启。


## 关联文件路径（原样引用，不改）
- 胜出配置(网页按钮默认): ~/diag_tools/slam_async.launch.py + slam_async_tuned.yaml (已拷至 ~/vln_backbone/launch/)
- cartographer 落选配置: ~/diag_tools/carto_cfg/ + cartographer_slam.launch.py
- 调优要点(摘录原文): async 换 sync(CPU抖动宽容) → v2拍板时已注明网页按钮在 async; map_update_interval 0.2→1.0; max_laser_range 12→8; travel 0.1→0.15
