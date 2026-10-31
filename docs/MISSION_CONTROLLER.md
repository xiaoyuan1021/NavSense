# 总体任务调度

mission_controller.py 组合 ChangeDetector 与 ReviewTask，实现控制层状态流：
building_baseline → patrolling → review_pending → reviewing → completed / failed / cancelled。
活动导航需要停止时先进入 stopping，收到取消终止确认后才能结束；无法确认停止时明确失败。

这里的 patrolling 是接收巡视观测的阶段，不包含巡视路线生成或导航执行。
finish_patrol() 由未来路线执行器明确调用，当前脚本演示注入这一信号。
所有导航指令仍是供适配器执行的字典，不能把此模块测试等同 Nav2 仿真完成。

## 接口

- establish_baseline(Frame, now_ns)：一次性建立参考，要求定位和检测有效且帧不过期。
- ingest(Frame, now_ns)：处理新观测、保存事件，复核期间将结果交给活动子任务；返回待执行命令。
- finish_patrol(now_ns)：根据最近有效状态筛选待复核目标。
- tick(now_ns)：周期检查断流、总时限，串行派发复核任务。
- navigation_result(goal_id, outcome, now_ns)：转交导航终止结果，隔离旧 goal_id。
- cancel(now_ns)：清空待执行列表，取消活动复核，必要时等待停止确认。
- report()：返回事件、复核结果、未解决目标、状态历史与配置的独立快照。

调用方必须消费所有接口返回的命令，不能只消费 tick 的返回值。
命令执行层尚未实现；当前需要输入已变换到参考系的 Frame，深度可见性可通过之前的模块预先计算。
时间必须映射到同一单调纳秒时间轴。适配器即使没有收到观测，也必须周期调用 tick。

## 目标筛选与完成条件

巡视结束时，对已确认且仍存在、状态为 uncertain 或 suspected_missing 的物体排队复核。
未确认新候选或其他不能安全派发的目标保留为 unresolved，不冒充成功。
默认最多复核 10 个目标，超出上限的也明确记入 unresolved。
同时最多执行一个 ReviewTask，避免两个复核目标争用导航控制权。
等待期间新观测已解决的目标会跳过，不再产生多余导航。

所有复核成功且无未解决目标才 completed。子任务普通失败会记录目标并继续处理剩余队列，
最终以 failed / unresolved_reviews 结束；navigation_stop_unconfirmed 则立即阻止所有后续任务。
没有巡视观测，或最后巡视结果来自无效定位/检测，都不能宣告成功。

## 时效与异常

MissionConfig 默认 sensor_timeout_ns=5 秒、max_observation_age_ns=0.5 秒、
total_timeout_ns=600 秒、max_reviews=10。各时长均用纳秒整数配置。
过期、重复、乱序帧丢弃并计数，不刷新上次有效采集时间，因此无法用积压帧掩盖断流。
断流判断以采集时间为基准，超时优先于本次到达的迟到数据；超时任务不会自动复活。
这里没有观测队列，仅定义入口丢弃策略；有界队列和执行线程仍待适配层实现。

复核期间定位失败会请求停止任务；检测暂时无效会暂停新的复核派发，已有观察阶段由子任务时限约束。
停止活动导航有单独的取消确认宽限期，任务总时限不意味着机器人已经停止。
用户取消与失败都会保留历史；终态耗时冻结，后续 tick 不会使报告时间增长。

## 脚本流程演示

```powershell
python src/obstacle_perception/tools/run_mission_demo.py --input src/obstacle_perception/data/observations/change_demo.json --output output/mission_controller_demo.json
python -m unittest discover -s src/obstacle_perception/test -p test_mission_controller.py -v
```

演示固定使用 change_demo：建立参考 → 前七帧巡视 → 遮挡目标入队 → 注入 0.75 秒导航到达 →
后续观测确认移除 → 任务结束。输出含全部变化事件与复核状态历史。
导航成功、巡视结束均为脚本注入，观测也是预录序列；机器人动作不会改变输入图像。
报告明确 execution=scripted_controller_demo，实际路程为 null。

17 项新增测试覆盖流程闭环、无变化、不可达目标、断流取消确认、定位失败、无效检测、
过期帧、任务时限、复核队列上限、串行导航、未解决目标和终态快照。
后续工作是执行适配器、传感器队列与 ROS/Nav2 仿真验证。
# 从保存的参考记录启动新巡视

首次巡视使用 `establish_baseline(frame, now_ns)`。后续巡视可加载已验证的
`ReferenceMap`，在上游确认重定位成功后调用：

```python
from reference_store import load_reference
from mission_controller import MissionController

reference = load_reference('reference.json')
mission = MissionController('patrol-2', viewpoints)
mission.establish_reference(
    reference, map_id='room-v1', frame_id='map', session_id='patrol-2',
    localization_ok=True, now_ns=0,
)
# 后续 ingest 的采集时间必须晚于初始化时刻，且使用当前会话同一时钟。
```

`viewpoints` 由调用方提供。地图 ID、参考坐标系必须匹配，session ID 必须不同于
源会话；`localization_ok` 是上游的明确断言，这个接口本身不执行 SLAM 或重定位。
使用保存的检测配置，报告同时记录生效配置和参考来源。旧会话的确认计数、任务状态和
导航命令不会恢复。加载不是传感器观测：没有新帧不能完成巡视，断流检测也不会被关闭。
在已有等待状态下加载不会重置任务或传感器期限。

本轮结束后可通过 `mission.detector.export_reference(map_id, session_id)` 导出下一轮
参考，并用 `save_reference` 保存到新路径。事件报告需要单独保存；这不是任务断点恢复。
