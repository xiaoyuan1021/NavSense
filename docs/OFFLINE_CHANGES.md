# 离线变化判断基线 v2

本轮按规划阶段 2 的允许路径，提前用观测回放验证状态规则。
阶段 1 的真实感知、定位及 ROS 集成仍待验证；这里没有从点云自动识别类别。
现已支持可选 depth_view 输入，自动计算几何可见性，详见 [深度可见性](DEPTH_VISIBILITY.md)。

## 运行

仅需 Python 3.10+ 标准库，不需要 NumPy、ROS 或 GPU。在仓库根目录执行：

```powershell
python src/obstacle_perception/tools/replay_changes.py --input src/obstacle_perception/data/observations/change_demo.json --output output/change_report.json
python -m unittest discover -s src/obstacle_perception/test -p test_change_detection.py -v
```

输出已存在时拒绝覆盖，请另选文件名。示例有 12 帧，依次输出 moved、added、removed 三个事件。
同一个椅子先移动，再连续三帧被遮挡（输出 uncertain），最后连续三帧历史位置可见但未检出，才确认 removed。
这是合成规则测试，不是实机、仿真导航或感知准确率实验。

## 输入与身份

JSON 顶层含 schema_version=1、baseline、frames 和可选 config。
baseline 是人工确认的参考观测，不代表已实现自动基线建图。每帧包含：

- timestamp_ns：非负整数时间，同一回放严格递增。
- frame_id：固定参考系，例如 map；不同坐标系直接拒绝，不暗中执行变换。
- localization_ok：必须为布尔值，由上游定位模块提供。
- detections：必填数组，每项包含 category、三维 position（米）、evidence（非空证据引用）。不使用检测器帧内 ID。推理成功且无目标时显式填写 []，缺失字段直接报错。
- detections_valid：可选布尔值，默认 true。推理失败或检测断流时填写 false，并将 detections 设为 []；此时暂停所有变化判断、清空连续确认计数，不创建新目标。基线不接受无效检测。
- visibility：内部物体 ID 到 clear / occluded / out_of_view / invalid_depth / unknown 的映射。
  遗漏默认 unknown；未知物体 ID 报错，避免拼写错误被静默忽略。

visibility 也支持结构化证据：`{"status":"clear","source_id":"depth","timestamp_ns":100000000,"reference":"capture/1"}`。
source_id 表示稳定的数据源，不能为每帧生成新的 source_id；timestamp_ns 是实际采集时间，reference 是证据引用。
旧字符串标注仍兼容，按每个观测时间生成独立 annotation 证据；只适合人工逐帧标注，不可用于伪装重复的传感器采集。

内部 ID 从 obj-0001 开始，按参考观测顺序分配，新目标继续递增，不复用被淘汰的候选 ID。
clear 必须表示该记录最后确认位置进入视野、深度有效且未遮挡，不能仅表示相机在线。
change_demo.json 的可见性由场景作者标注；depth_change_demo.json 使用投影与深度比较。
报告中的 position 是最后确认位置，待确认位移不会覆盖它。

## 确认与失效规则

默认同类别且距离不超过 1 米才进入关联候选。只接受双方各有一个候选的关联；
有歧义时输出 uncertain，不强制选最近目标，也不将有歧义的检测新建为物体。

位移达到 0.2 米时启动移动确认。新增、移动和重新出现都需要三次连续、位置一致的观测；
连续候选必须距离该段首个候选位置不超过 0.15 米，避免缓慢漂移无限累计。
消失需要三次连续 clear 且无匹配检测；遮挡、未覆盖、无效深度、未知可见性均中断消失计数。

定位不可靠、关联歧义、观测间隔超过 1 秒都会重置确认计数。
定位失效期间不会创建新物体或确认事件。参考系和时间非法的帧直接拒绝，状态不推进。
未确认新目标一旦漏检即淘汰；已确认记录保留。确认消失后再次看到，需要三帧确认 reappeared。
确认移动后更新参考位置，连续看到同一位置不会重复发 moved。

消失确认按每个物体、每个来源已计入的采集时间去重：重复或更旧的 clear 证据不增加计数，
输出 reused_or_out_of_order_visibility。短时重复不破坏已有计数；若距离最近一次有效 clear 观测
超过 max_gap_ns，则清空旧计数，避免重复采集无限维持一段确认序列。采集时间记录在计数重置后仍保留。

未确认候选新增 candidate_ttl_ns 参数（默认 2 秒）：距离最后一次唯一匹配达到此时长，
在关联前淘汰，输出 discarded / candidate_expired；歧义不会刷新这个时间。
后续检测可建立全新候选，再从第一帧开始确认。已确认物体不适用该过期策略。

输出包括每帧状态及事件列表。事件保留对象、类别、时间、坐标系、前后位置、参考证据、
本次证据、连续支持观测、算法版本和完整配置。移除证据引用指向输入回放的 visibility 条目。
示例 evidence 路径只是合成标识，不是已采集图片。

## 已知限制与下一步

- 大于关联门限的同类位移可能表现为新增与疑似消失，不能承诺恢复物体身份。
- 同类目标靠近时可能持续不确定；应记录不确定比例，不能只报告误报率。
- clear 仍可能伴随检测器漏检，三帧规则只是基线，需要真实标注数据验证。
- 已实现参考点的深度可见性基线，未实现物体完整体积判断、全局定位漂移检测、观测置信度融合、跨进程地图持久化或导航复核。
- 下一步增加独立标注序列，做基线对比和事件级指标；之后才接仿真动作。

本轮验证：15 项变化判断 unittest 通过，覆盖稳定目标、确认计数、遮挡、消失、重新出现、
定位失效、时间断档、关联歧义、输入校验和示例复现。ROS/CTest 集成入口已添加，尚未在 ROS 环境执行。

Review 修复补充：新增 10 项状态机回归测试和 3 项深度回放回归测试，覆盖证据重复/乱序、
检测缺失/不可用、候选过期恢复、已确认记录保留及只读目标快照。
事件 algorithm_version 更新为 offline-baseline-v2；回放 JSON 容器 schema_version 仍为 1，原有示例无需迁移。
