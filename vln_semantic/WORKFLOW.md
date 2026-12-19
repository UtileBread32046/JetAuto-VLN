# VLN 语义工作流

## 链路

```text
探索器到达观察点 -> semantic_capture 抓拍和记录位姿
-> semantic_labeler 发送局域网图像模型
-> semantic_landmarks.json
-> vln_agent 根据指令生成 goto、turn、stop
-> 导航通过 /cmd_vel_nav 进入 cmd_vel_mux
```

## 网页操作

AI 页签可以执行、停止或只请求一次决策。执行任务结束后，底盘控制仍由 `cmd_vel_mux` 统一仲裁。语义模块不得直接打开 `/dev/rrc`，也不得直接发布最终 `/cmd_vel`。

## 模型不可用时

抓拍文件保留在队列中，标注失败只记录错误并等待下一次重试。模型服务异常不能阻塞底盘、雷达、相机或网页服务。

## 文件契约

- `captures/cap_*.jpg` 和 `capture_index.json` 是抓拍队列
- `semantic_landmarks.json` 保存地标、别名和地图坐标
- `/tmp/vln_state.json`、`/tmp/vln_cmd.json`、`/tmp/labeler_state.json` 是运行状态

## 手动诊断

```bash
touch /tmp/capture_now
echo 3 > /tmp/capture_burst
```

停止语义处理时，应停止对应 labeler 进程或使用项目启动器，不要启动旧的并发 watchdog。恢复后先检查相机数据流和定位 TF，再恢复 VLN 任务。
