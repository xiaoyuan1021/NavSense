# 有界主动复核任务控制器

review_task.py 实现单个目标的复核生命周期，不依赖 ROS；它返回命令，不直接操作机器人。
后续导航适配器负责执行 navigate / cancel_navigation，回传带 goal_id 的终止结果。
目前未实现 Nav2、路径规划、实际可达性计算，也未完成总体建基线/巡视任务调度。

## 控制接口

- ReviewTask(task_id, object_id, frame_id, viewpoints, config)：创建 pending 任务。
- tick(now_ns)：检查超时；pending 时选择观察点并发出 navigate 命令。
- navigation_result(goal_id, outcome, now_ns)：outcome 为 succeeded / failed / cancelled。
- observation_result(goal_id, detector_result, now_ns)：使用 ChangeDetector 的逐帧输出更新复核结论。
- cancel(now_ns)：取消任务；导航中先请求取消，等待导航终止确认。
- report()：返回状态、原因、尝试次数、耗时、结论和状态历史。

所有时间由调用方注入，使用同一个单调递增的纳秒时间轴（允许相同时间的不同回调）。
观测采集时间必须映射到这一时间轴，不能直接混用系统时钟和 ROS 仿真时间。
总体适配器需要周期调用 tick，断流时也必须检查超时。

Viewpoint 包含名称、参考系内位置、yaw、reachable、path_cost_m 和 target_ids。
控制器只选择已标记可达且覆盖当前目标的点，按路径代价、名称稳定排序；每个点最多尝试一次。
reachable 和路径代价是上游输入，当前演示为手写数据，不代表已经执行全局规划或证明能看见目标。
目标 ID 是物体记录 ID，不是帧内检测序号；task_id 必须在运行期间唯一以隔离迟到回调。

## 状态与约束

pending → navigating → observing → completed。
导航失败或观察超时回到 pending，换一个未尝试的点；次数用尽或无剩余点时进入 failed。
导航超时/取消进入 cancelling，收到同 goal_id 的终止结果后才结束取消或允许下一次导航。
同一任务不会在旧目标未确认终止时发出新 navigate。

默认限制：最多 3 次尝试、单次导航 30 秒、观察 5 秒、取消确认 5 秒、总任务 90 秒。
达到时间上限即超时。总任务超时遇到仍在执行的导航，会额外进入最多 5 秒的停止确认阶段。
取消无确认时结果为 failed / navigation_stop_unconfirmed；这不代表机器人已停下，
上层必须阻止新移动任务，等待导航层确认安全状态，不能把该失败视作普通重试。

观察结果必须满足参考系匹配、目标 ID 匹配、goal_id 匹配、采集时间严格晚于到达时间。
仅 unchanged / added / moved / removed / reappeared 可以完成复核；uncertain 或 suspected_missing 继续等待。
removed / previously_confirmed 是旧结论，不会被当作本次复核的新证据。
超时先于同一时刻的成功结果处理；迟到旧目标回调不会改变当前任务。
终态耗时冻结，不因之后的 tick 增长。

## 脚本演示与验证

```powershell
python src/obstacle_perception/tools/run_review_demo.py --input src/obstacle_perception/data/observations/depth_change_demo.json --output output/review_controller_demo.json
python -m unittest discover -s src/obstacle_perception/test -p test_review_task.py -v
```

本演示固定使用 obj-0001、预设点和 0.5 秒的“导航成功”注入响应；后续观测来自深度变化回放。
最终 1.2 秒确认 removed，控制器进入 completed。它只验证控制器与变化判断的数据接口。
报告 execution=scripted_controller_demo，actual_navigation_distance_m=null，不能作为机器人移动、
主动复核降低误报或仿真端到端完成的证据。输入其他数据不保证完成，演示 CLI 不是通用任务调度器。

16 项测试覆盖观察点过滤、取消确认、失败/重试上限、时间边界、迟到回调、旧观测/旧结论拒绝、
参考系检查、终态耗时和变化判断接口。下一步需要总体任务调度与 Nav2 适配器，并在仿真中实测执行。
