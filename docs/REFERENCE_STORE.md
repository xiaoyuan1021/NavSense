# 跨轮次参考记录

reference_store.py 提供版本化 ReferenceMap、完整性校验和独占发布；ChangeDetector 提供
export_reference / from_reference 两个接口。用于新一轮巡视复用已确认物体，不是运行中任务检查点。

## 保存和加载

```python
from change_detection import ChangeDetector
from reference_store import save_reference, load_reference

# detector 已在当前轮次处理观测；地图身份应来自实际保存的地图版本。
save_reference(detector.export_reference('room-map-v1', 'patrol-1'), 'reference.json')
reference = load_reference('reference.json')
next_detector = ChangeDetector.from_reference(
    reference, map_id='room-map-v1', frame_id='map', session_id='patrol-2',
    timestamp_ns=0, localization_ok=True)
```

加载者必须明确给出新会话、当前时间、相同地图身份和参考系，以及已验证的重定位状态。
同名 map 坐标系不代表同一地图：map_id 也必须一致。输入不同地图时拒绝加载，
不能靠改 frame_id 或放宽距离阈值掩盖参考系漂移。
当前代码只能校验调用者提供的身份和状态，不能自行证明 SLAM 重定位成功。
真实地图应以地图文件版本/摘要命名，并由定位层验证坐标一致性。

## 保留与重置

保留所有已确认物体的 ID、类别、最后确认位置、证据、检测分数、模型版本，以及 present 状态。
已移除记录也保留，下轮重新观察到仍需要重新出现确认。
下一个 ID 序号保留，包括被丢弃候选占用过的编号，避免历史报告身份被复用。
保存完整检测器配置、参考系、地图身份、源会话和快照时间。

未确认候选不保存。连续命中/漏检次数、候选位置、待确认支持观测、深度采集时间水位均重置。
新会话允许采用新的时间原点，首个输入时间必须严格晚于 from_reference 的 timestamp_ns。
因此此功能不支持同一采集会话断点恢复，也不能用新 session_id 包装旧传感器数据继续累计。
对同一会话的恢复需要额外持久化全部运行状态，此处明确拒绝与源会话相同的 session_id。
加载后再次导出只能使用当前地图与会话标识，不能静默改名。

新事件带 reference_context，包含地图、当前/源会话及参考快照时间；
完整事件历史仍由各巡视报告保存，ReferenceMap 本身不是事件日志或图像数据库。

## 文件一致性

JSON 包含 schema_version=1 的 payload 和规范化 payload 的 SHA-256 摘要。
加载时检查格式版本、完整配置/检测元数据、重复键、物体 ID 唯一性与序号、布尔状态、有限坐标和分数。
默认最多读取 16 MiB。摘要用于发现意外损坏，不是签名，也不能防止有人重新计算摘要篡改内容。

保存时先在目标目录写临时文件并 flush/fsync，再通过硬链接独占发布目标名称，最后清理临时文件。
已有文件永不覆盖；不支持硬链接的文件系统会报错，不退化为可能暴露半文件的写法。
此操作避免正常运行时的半写入可见性；并不承诺所有文件系统在掉电后的目录元数据持久性。
图像证据引用的文件需另行保留；它们不会被打包进参考 JSON。

## 两轮合成演示

```powershell
python src/obstacle_perception/tools/run_reference_demo.py --input src/obstacle_perception/data/observations/change_demo.json --reference-output output/reference_patrol1.json --output output/reference_two_sessions.json
python -m unittest discover -s src/obstacle_perception/test -p test_reference_store.py -v
```

演示把 change_demo 的前六帧作为第一轮，保存两条确认记录，再从文件建立第二轮检测器。
第二轮时间显式重置，沿用物体身份，在遮挡后移除时输出同一对象的 removed 事件。
这是合成数据持久化演示，不是实际 SLAM 重定位或完整 MissionController 断点恢复。
12 项新增测试覆盖文件往返、候选/计数重置、ID 不复用、移除后重现、地图/会话限制、
完整性校验、无覆盖发布和失败清理。累计 142 项 Python 测试通过。
