# 事件级评估

evaluate_changes.py 对独立标注 JSON 与回放事件报告做一对一匹配，使用 Python 标准库。
标注放在 data/annotations，不能从预测结果反推真值。现有两份标注按合成场景设计编写，
仅用于回归验证，不是独立采集的测试集，也不能用于宣称真实准确率提升。

```powershell
python src/obstacle_perception/tools/evaluate_changes.py --predictions output/change_report_review_fixed.json --truth src/obstacle_perception/data/annotations/change_demo.truth.json --output output/change_metrics.json
python src/obstacle_perception/tools/evaluate_changes.py --predictions output/depth_change_report_review_fixed.json --truth src/obstacle_perception/data/annotations/depth_change_demo.truth.json --output output/depth_metrics.json
```

预测报告由 replay_changes.py 生成，运行命令见 OFFLINE_CHANGES.md 和 DEPTH_VISIBILITY.md。
输出文件已存在会报错，请使用新文件名。预测和标注都使用 schema_version=1。

## 真值和匹配

每个标注事件包含 kind、category、frame_id、before、after、onset_ns、deadline_ns。
onset 是实际变化开始时间，不是算法确认时间；deadline 是事先设定的最晚可接受确认时间。
新增 before=null，移除 after=null。所有坐标以米为单位并处于同一参考系。

匹配必须满足事件类型、类别、参考系相同，前后位置误差均在 tolerance 内（默认 0.25 米），
确认时间在标注时间窗口内。不能用预测物体 ID 直接当真值身份。
同一预测和标注最多各使用一次，重复告警计为误报；过早或超时告警计为误报，同时对应真值计为漏报。
使用最大基数二分图匹配，避免简单贪心在重叠时间窗口中少算 TP。
它不优化全局最小延迟；真实评估应避免同类同位置事件时间窗重叠，并审查输出的匹配索引。
当前实现面向小型巡视，尚未对大规模长期日志做性能优化。

## 指标

- overall 和 by_kind：TP、FP、FN，precision=TP/(TP+FP)，recall=TP/(TP+FN)。
- mean_confirmation_delay_s：匹配事件确认时间减真值开始时间，单位秒。
- uncertainty：uncertain 和 suspected_missing 状态占对象帧的比例，不包含 discarded。
- unmatched 索引：用于定位具体误报和漏报。

分母为零时输出 null，不能将没有预测或没有真值解释为满分。
每个报告对应一轮巡视时，overall.fp 就是这一轮误报数。
对象帧不确定比例依赖检测器产生的记录数量，不能代替真值对象覆盖率；漏掉的目标由 FN 单独反映。
导航复核时间和路程尚未实现，不能由回放事件确认延迟替代。

本次示例结果：change_demo 为 TP=3、FP=0、FN=0；depth_change_demo 为 TP=1、FP=0、FN=0；
二者平均确认延迟均为 0.2 秒。以上仅是合成回归场景结果，不是性能或泛化能力结论。
