# rtabmap_rgbd.launch.py — 13.1.5 变体: 里程计走 /odom 话题而非 TF
# (底盘EKF的 odom->base TF 在 Nano 满载时落后1.1s, rtabmap按图像时刻查TF必炸;
#  /odom 话题时间戳由发布者即时打, 新鲜. 雷达也不参与, 纯RGB-D三输入同步最稳)
import launch
import launch_ros.actions


def generate_launch_description():
    parameters = {
        'frame_id': 'base_footprint',
        'odom_frame_id': 'odom',     # subscribe_odom=False时此参数默认空串 → TF查询"空→base"必炸
        'subscribe_depth': True,
        'subscribe_scan': False,
        'subscribe_odom': False,       # odom踢出同步组: 4路跨进程同步在Nano上从未配对成功
                                        # 里程计改走TF, 戳由 tf_fresh.py 桥新鲜供给
        'approx_sync': True,
        'approx_sync_max_interval': 0.6,  # 实测 rgb/depth 同源戳互差仅 10ms(11-14 探针),
                                           # 0.25s 窗口余量已足. 曾经的 3.0 是 discovery 抽奖
                                           # 时代的误诊补偿(当时"配不上"真相是 rtabmap 入不了
                                           # 图, 不是窗口太窄) — 3.0 窗口的真实代价: rgb/depth
                                           # 最大错配 3 秒, 原地转 0.15rad/s 时点云错位可达
                                           # 26° → 建出来的图"撕裂/重影". Discovery Server
                                           # 确定化之后, 窗口收回正常档.
        'queue_size': 30,
        'wait_for_transform': 2.0,   # 底盘EKF的odom→base TF满载落后0.3~1.9s, 默认0.2s必超时
        'use_action_for_goal': False,
        # RTAB-Map 内核参数必须是字符串
        'Reg/Force3DoF': 'true',       # 地面轮式机器人, 约束3自由度
        'Reg/Strategy': '2',           # 视觉+ICP混合: 本环境大量白墙(弱纹理), 纯视觉配准
                                       # 大面积失败 → 位姿靠odom先验乱放; ICP用深度几何稳得多
        'Rtabmap/DetectionRate': '2.0',    # 11-16: 1Hz 时 2 分钟只攒 2 节点, 翻倍抢节点机会
        'Rtabmap/TimeThr': '1500',     # 11-17: 700→1500. A相118帧实测核均值0.31s但max已1.29s,
                                       # 加密度(Decimation 4→2)后给足余量; 超限=WM简化丢节点, 宁慢勿丢
        'Mem/IncrementalMemory': 'true',
        'Mem/InitWMWithAllNodes': 'true',
        # 11-17 清理: 'Mem/RehearsedNodesKept' 死参数(0.21.4 无此名, 对照 rtabmap --params 全表)
        # — rehearsal 由 Mem/RehearsalSimilarity=0.6(默认) 合并, rehearsed帧入库由
        # Mem/NotLinkedNodesKept=true(默认)保证, 原意图默认已满足.
        'Optimizer/Strategy': '1',
        # 11-17 清理: 'Grid/FromDepth' 死参数 — 0.21 改名 Grid/Sensor, 默认=1 恰为深度图, 等价
        'Grid/CellSize': '0.03',       # 11-17: 原 'Grid/Resolution' 死参数(0.21.4 无此名), 实际一直
                                       # 走默认 0.05(5cm). 换真名, 3cm 本意今日才真正上线
        'Grid/DepthDecimation': '2',   # 11-17: 默认4→2. 深度图先缩4倍(80x60, 2m处点距26mm)再建云;
                                       # 缩2倍=160x120, 点距13mm, 3cm体素不再一格吞4-6个点.
                                       # 候选点 4800→19200/帧, CPU 余量由 TimeThr 1500 兜底
        'Grid/RangeMax': '3.0',        # 2.2太紧: 车倒车后停在空旷角, 2-3m的货架/椅子带被误砍
                               # (11-15 二迭代: 3.0=保留近中场, 3m外仍砍)   # 11-14: Astra有效深度~2m, 5.0时代的2m外数据全是噪声带
                               # (上帝视角撕裂/漂浮碎片的主源). 近场重建.
        # 11-17 清理: 'Grid/ColorRadius' 死参数(0.21.4 无此名) — 11-16"加大到5cm治点云发灰"
        # 从未生效过. 发灰若复发, 根因在别处(rgb曝光/上色采样), 别再调这个.
    }
    remappings = [
        ('rgb/image', '/depth_cam/rgb/image_sync'),     # 11-16: 限流桥输出(info_bridge v2, 5Hz)
        ('rgb/camera_info', '/depth_cam/rgb/camera_info_sync'),  # 戳桥: 驱动的info打戳差268ms
        ('depth/image', '/depth_cam/depth/image_sync'),   # 同上
    ]
    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package='rtabmap_slam', executable='rtabmap', name='rtabmap',
            output='screen', parameters=[parameters], remappings=remappings,
            arguments=['-d']),
        # TF 树焊接桥: 底盘URDF树止于 depth_cam_link, 相机驱动树始于 camera_link,
        # 两棵树名字不同从未相连 → rtabmap "Could not convert rgb/depth msgs"
        launch_ros.actions.Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='cam_link_bridge',
            arguments=['0', '0', '0', '0', '0', '0', 'depth_cam_link', 'camera_link']),
    ])
