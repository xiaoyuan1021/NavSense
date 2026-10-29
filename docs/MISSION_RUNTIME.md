# 感知缓冲与执行适配接口

observation_buffer.py 和 mission_runtime.py 将感知生产者、任务控制器与异步导航端口分开。
本步定义并测试执行接口，尚未实现 ROS/Nav2 端口，也不创建实际后台线程或控制机器人。
用户已确认 VMware Ubuntu 尚未安装，因此当前继续离线开发，ROS 验收仍待环境就绪。

## 调用方式与线程约束

1. 创建 MissionController，显式调用 establish_baseline 建立参考。
2. 创建实现 NavigationPort 的驱动，构造 MissionRuntime(mission, driver)。
3. 传感器/推理生产线程调用 submit_frame(Frame, received_ns)。
4. 唯一工作线程定时调用 step(now_ns)，即使没有输入也不能停止调用。
5. 路线执行器在同一工作线程调用 finish_patrol(now_ns)；取消调用 cancel(now_ns)。

只有 submit_frame 与导航完成回调允许从任意生产线程调用。其余接口、report 和 mission 状态读取
均由同一个工作线程负责。不要绕过运行时并发操作 MissionController。
所有 now/received/capture 时间必须使用同一单调纳秒时间轴，ROS 时间重置需要显式重建运行。
基线建立目前是显式初始化，不能将任意首帧自动当作经过确认的参考地图。

## 感知队列

默认容量 5，满时丢最旧帧；每次 step 最多消费最新的有效帧，其余就绪帧记为 superseded。
入队与消费时均检查最大帧龄，默认取任务配置的 0.5 秒。重复或乱序采集时间直接拒绝。
生产者刚入队但时间晚于工作线程本次采样时间的帧保留到下一次循环，不算过期。

统计含 accepted、overflow、superseded、stale、out_of_order、consumed、queued，
以及最后一次/最大消费延迟（当前工作时间减采集时间）。这些计数不是算法帧率或推理耗时。
被丢弃的观测不进入状态机，不能把三张排队帧直接变成三次连续确认。
任务层仍按最后实际处理的采集时间检查断流，旧帧不能无限刷新健康状态。

这是推理结果帧队列；以后原始图像的同步/推理队列还需适配层单独限流。
Frame 已冻结字段与可见性映射，入队后不允许更改输入观测。

## 导航端口契约

NavigationPort.start(command, on_terminal) 和 cancel(goal_id) 必须快速返回、不得阻塞工作线程。
command 包含 goal_id、frame_id、position、yaw。start 注册的回调仅在导航真正终止时调用，
参数必须是 succeeded / failed / cancelled。目标被接受、取消请求被接受，都不是终止确认。

回调仅入队，由 step 串行处理，不在回调线程改变任务状态。默认回调队列容量 32，溢出时
记录故障并中止任务；不能像普通图像一样静默丢失控制事件。
重复或旧 goal_id 回调记录为 stale，不影响当前目标。
observe 命令表示切换到观察阶段，传感器持续运行，ReviewTask 只接受到达之后的采集数据。

驱动 start 抛异常时，可能已经部分发送成功：运行时保留活动 goal_id，尝试取消，等待终止确认。
cancel 抛异常时不会伪造 cancelled，也不会无限递归重试；超过取消时限返回 navigation_stop_unconfirmed。
报告的 navigation_stop_confirmed 仅在没有未确认活动目标时为 true。
驱动内部阻塞无法由本运行时抢占，真实实现必须使用异步动作客户端；线程退出也需调用 cancel 并持续处理确认。

## 验证与范围

```powershell
python -m unittest discover -s src/obstacle_perception/test -p test_mission_runtime.py -v
```

15 项新增测试使用显式 FakeNavigation，验证并发生产者的容量约束、队列丢弃/延迟、
异步结果串行处理、检测与任务闭环、取消确认、驱动异常、无效观测、回调溢出与断流。
累计 117 项 Python 测试通过。这只证明离线接口行为，不证明 Nav2、硬件或仿真集成。
接下来仍需真实导航端口、传感器时间映射、实际路径可达性查询和 Linux/ROS 验收。
