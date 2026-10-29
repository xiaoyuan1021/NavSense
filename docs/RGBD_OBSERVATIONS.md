# 从二维检测和对齐深度建立三维观测

rgbd_observations.py 将限定类别的二维检测输出与对齐深度结合，生成 ChangeDetector 可用的 Frame。
replay_rgbd.py 接通基线建立、投影、历史点可见性与变化事件；这一步没有训练或运行视觉模型。

```powershell
python src/obstacle_perception/tools/replay_rgbd.py --input src/obstacle_perception/data/rgbd/surface_demo.json --output output/rgbd_surface_report.json
python -m unittest discover -s src/obstacle_perception/test -p test_rgbd_observations.py -v
```

示例只有二维框和深度，不包含手写三维检测位置。基线物体表面被恢复到 map 的 (2,0,0)，
前三帧为遮挡，后三帧为背景，最终在 0.6 秒确认 removed。
这是合成几何链路，不是相机采集、训练效果或 SLAM 验证。

## 输入契约

每帧包含 timestamp_ns、frame_id、localization_ok、image_width、image_height、model_version、
detections_2d 和 depth_view。depth_view 使用 DEPTH_VISIBILITY.md 的内参、外参、时间与米制 Z 深度契约。
要求 RGB 检测坐标已映射到校正、对齐后的深度图，不接受未经映射的缩放/裁剪/letterbox 坐标。
检查尺寸一致只是必要条件，不能证明实际配准正确；上游需要保证标定和图像对齐。

每个二维检测包含 category、bbox_xyxy、confidence、evidence。
bbox_xyxy=(left,top,right,bottom)，使用左上含、右下不含的像素区间；深度采样点用整数像素坐标。
confidence 是检测器给出的 [0,1] 分数，不是变化事件概率；model_version 必须标识实际模型版本。
evidence 引用图像，depth_view.evidence 引用深度。示例的 fixture 路径仅为合成标识。
检测不可用时显式 detections_valid=false 且 detections_2d=[]；缺失检测数组直接报错。

## 三维估计

1. 校验时间同步（默认 RGB 与深度最多相差 50 ms）、尺寸与刚体变换。
2. 拒绝低于 0.5 的检测分数及部分超出图像的框，不通过裁剪伪装成完整观测。
3. 取框中心宽高各 50% 的区域，过滤无效/超量程深度，默认有效范围 0.1–10 米。
4. 至少 5 个有效样本，且有效比例至少 50%。求深度中位数和 MAD，
   将偏差大于 max(0.03 米, 3.5×MAD) 的样本视为异常值。
5. 内点至少 5 个且占有效样本至少 70%；深度跨度超过 0.2 米时拒绝混合/倾斜表面。
6. 内点通过针孔模型反投影为光学坐标，取三个坐标轴的中位数，
   再用验证过的外参逆变换 p_reference=Rᵀ(p_camera-t) 得到参考位置。

这些默认阈值是可解释基线，需通过独立数据调参；可在顶层 projection_config 覆盖。
所有投影诊断保留有效数、内点数、MAD、深度跨度、图像/深度证据及配置。

输出是可见表面代表点，不是完整物体几何中心，也不能直接当作原 C++ 点云簇质心的等价替代。
视角变化会改变可见表面，背景占多数、遮挡或大面积倾斜表面仍会影响估计。
后续应使用实例掩膜、完整几何或外观关联降低这些误差，并以不同视角数据测量位置稳定性。

## 不能把投影失败当作目标消失

RGB-D 不同步，或任何二维检测因置信度/有效深度/几何一致性不足被拒绝，整帧会标记
detections_valid=false，且不向变化判断提交部分检测列表。成功的部分估计仍保留在诊断中。
这是保守的全帧策略：一处坏框会暂缓其他物体的更新，但避免把“检测到了却无法定位”当作“没检测到”。
未来可增加按目标的不可判定区域，当前不能静默跳过坏框后继续确认消失。

正常推理得到空列表且同步有效时，允许历史位置的可见性结果支持消失判断。
历史点检查和三维估计共用同一 DepthView 标定，复用原来的采集时间去重与多帧规则。

Detection 新增 confidence、model_version，并写入确认事件及连续观测证据。
旧的手写三维观测仍兼容，缺省值为 1.0 / unspecified，这不代表模型经过校准或存在真实训练模型。

13 项新测试覆盖逆变换、深度异常值、双层表面、空洞、同步失败、图像尺寸、低分数、
部分框失败、元数据传递及从二维框到消失事件的完整离线链路。累计 130 项 Python 测试通过。
