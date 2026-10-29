# 基于深度的可见性判断

depth_visibility.py 为历史参考点提供可见性证据；replay_changes.py 将结果接入原有多帧状态机。
仅依赖 Python 3.10+ 标准库。标注 visibility 回放仍可使用；同一帧不能同时提供 visibility 和 depth_view。

## 运行示例

在仓库根目录执行，输出文件已存在时需换名：

```powershell
python src/obstacle_perception/tools/replay_changes.py --input src/obstacle_perception/data/observations/depth_change_demo.json --output output/depth_change_report.json
python -m unittest discover -s src/obstacle_perception/test -p test_depth_visibility.py -v
```

示例使用 5×5 的合成深度图，共 12 帧；没有手写 visibility 标签。

| 帧 | 深度条件 | 几何结果 | 状态机行为 |
| --- | --- | --- | --- |
| 1–3 | 前方 1 米处有表面，历史位置深度 2 米 | occluded | uncertain，不确认消失 |
| 4–6 | 2 米处仍有表面，但无检测 | unknown | uncertain，保留检测漏检可能 |
| 7–9 | 深度为 null | invalid_depth | uncertain |
| 10–12 | 背景在 4 米处 | clear | 连续三次未检出后确认 removed |

预期仅一个 removed 事件，时间 1.2 秒。合成几何测试不代表真实相机准确率或主动复核结果。

## 坐标、时间与数据契约

每个观测帧可附带 depth_view，包含以下字段：

- reference_frame：必须等于观测的稳定参考系，例如 map。
- timestamp_ns：深度采集时间；默认与观测时间相差超过 50 ms 时返回 unknown。
- evidence：可追溯的深度证据引用，示例使用 synthetic/depth/帧号。
- width、height、fx、fy、cx、cy：校正后的针孔相机尺寸与内参。
- reference_to_camera.rotation：3×3 正交、行列式为 +1 的旋转矩阵。
- reference_to_camera.translation：3 维平移，单位米。
- depth_m：height 行、width 列的嵌套数组，单位米；null 表示无数据。

变换方向明确为 p_camera = R * p_reference + t。相机使用光学坐标：右为 X、下为 Y、前为 Z。
这不同于旧合成点云发布器的 Z 朝上坐标；使用真实数据时必须提供正确的外参，不能直接套用单位矩阵。
深度必须是相机光轴 Z 值，不是点到相机的欧氏距离，也不是未经换算的毫米值。
内参必须与深度图对应；输入假定已经校正畸变，外参对应本次深度采集时间。

投影为 u=fx*x/z+cx、v=fy*y/z+cy。实现以 floor(u)、floor(v) 选取所属像素格。
默认检查周围 3×3 区域，要求完整覆盖且全部深度有效。
原始深度值中的 0、负数、非有限值、超量程值均视为无效，不当作“无限远背景”。
JSON 文件使用 null 表示缺失值，避免写入非标准 NaN/Infinity。

## 判定规则与参数

可在回放顶层 visibility_config 中覆盖以下参数：

| 参数 | 默认值 | 用途 |
| --- | --- | --- |
| depth_margin_m | 0.15 | 深度比较容差，米 |
| max_depth_m | 10.0 | 有效深度上限，米 |
| patch_radius | 1 | 像素检查区域半径，1 对应 3×3 |
| max_time_offset_ns | 50000000 | 深度和观测时间差上限 |

1. 时间不同步返回 unknown；参考系不一致或标定非法直接报错。
2. 目标位于相机后方、图像之外或检查区域跨越边界，返回 out_of_view。
3. 目标超量程或区域中任何深度无效，返回 invalid_depth。
4. 任意有效样本比目标深度近超过容差，返回 occluded。
5. 全部样本比目标深度远超过容差，返回 clear。
6. 其余情况返回 unknown：历史位置附近仍有表面，不能直接认定物体消失。

这些是保守的几何规则，不是经过标定优化的最终阈值。定位异常仍由原状态机拦截；
即使 visibility_checks 几何结果为 clear，localization_ok=false 时也不会确认消失。
检测到匹配目标时，匹配分支优先；clear 不会覆盖正检测证据。

## 证据与限制

每帧输出 visibility_checks，包含对象 ID、状态、原因、深度时间、证据引用、相机坐标、
投影像素、有效样本数、深度范围和本次可见性配置。提前退出时只记录已经计算的字段。
消失事件的 supporting_observations 通过对象 ID 和观测时间可关联到这些检查记录。
修复后每条支持观测还包含 visibility_source_id 和 visibility_timestamp_ns，evidence 直接引用实际深度来源。
同一深度图即使与多个观测都满足 50 ms 同步门限，也只能累计一次消失证据。
当前 depth_view 回放按单一 depth 数据源处理；未来支持多相机时需显式扩展稳定来源标识。
replay_changes 通过 visibility_targets() 获取不可变参考目标快照，不再直接读取状态机内部记录。

目前只检查历史参考点附近的小区域，没有目标包围体、形状或外观模型。
大物体、自身前表面、薄物体、空洞、透明反光表面和深度配准误差都可能导致持续不确定或错误证据。
同类大位移、SLAM 漂移等限制仍遵循离线变化判断文档。需要用独立数据评估误报、漏报及不确定比例。

本轮新增 17 项测试，覆盖遮挡、表面仍在、有效背景、无效深度、边界、时间同步、
坐标变换、Z 深度约定、标定校验以及状态机端到端行为。尚未运行真实 RGB-D 或 ROS 集成测试。
Review 后补充了深度重复采集、缺失 detections 和推理不可用三项端到端回归测试。
