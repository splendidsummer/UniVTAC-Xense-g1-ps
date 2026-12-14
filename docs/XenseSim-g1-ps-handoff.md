# XenseSim 双指从 G1-WS 换到 PS

使用厂商 X-G1 UMI 夹爪装配的独立探针见 [X-G1 UMI 夹爪与 G1-PS](X-G1-UMI-integration.md)。本文其余运行步骤使用 Franka WS 机械装配。

目标是复用发行包的 FemSensor 接口、使用 PS 的实际响应。G1-PS 是这里的用户称呼；请厂商确认它在 xensim 中的型号标识及与 XTac-UMI G1 指尖 GS-PS-01 的对应关系。现阶段未启用 PS，未更改 WS 默认值。

## 已核实的输入

在 isaac_xensesim4.5_dist_v1.1.0.zip 中，pip_prebundle/xensim/assets/fem/ 只有两项。只读检查数组得到：

- g1-ws.npz：node 为 (2100, 3)，elements 为 (1292, 8)，另外有 KF、MF 稀疏矩阵和表面节点索引。
- g1-ws_table.npz：weights 为 (60, 60, 18)，ref 为 (700, 400, 3)。这是 WS 文件中的数组轴顺序，不是对 PS 参数或输出分辨率的要求。

本机 GS-PS-01 的 STEP 是外壳装配文件；GSPS01.xpack 位于实机 xensesdk 配置目录。未找到把它作为 FemSensor 模型或标定表加载的公开接口。

## 有 PS 文件后的接入顺序

1. 索取与该版本 xensim.core.FemSensor 兼容的 PS 有限元文件、配套标定文件，以及参考输入输出。确认是否要按手指序列号分别标定。不要按 WS 的节点数或数组形状推造 PS 参数。
2. 在 office_usb_insert.py 的 setup_xense_sim() 中，保留左右两个独立实例，把每个实例的 fem_file、calibrate_file、depth_size 指向对应的 PS 配置。不要覆盖发行包里的 WS 文件。
3. 在 add_leftfinger_camera()/add_rightfinger_camera() 核对安装变换、正交视野、分辨率、光轴、左右方向与裁剪范围。在 update_xense_sim() 核对空载零面、深度的符号与缩放。示例的 5 mm 零面和乘数 500 来自 WS 示例，要用 PS 参考输入验证。
4. 如果厂商确认接口不变，保留每个指尖的 step(物体世界位姿, 该指相机世界位姿, 对应深度, nstep=…) 和 update()。夹持其他物体时使用实际接触物体的位姿，不传 USB 插头的位姿。两指状态独立；步数和更新频率以 PS 配置为准。
5. 先测试一个指尖的空载、偏心按压、切向滑动和释放；与参考输出核对响应位置、方向和恢复。再测试左右单独接触，最后按相同仿真步保存机器人与双指图像。若要报告力的牛顿值，应另核对接口单位及同步参考载荷。

包内源码路径：xense/isaac/xense_peg_insert_tactile_office/office_usb_insert.py。这里描述的是厂商 4.5 / Python 3.10 后端；在本机 UniVTAC 5.1 / Python 3.11 中还需隔离调用或使用兼容版本。替换资产本身不会解决运行时版本差异。

## 本地 UniVTAC 的 PS 回放入口

完整的改动、回归测试和剩余限制见 [Xense PS 代码审查报告](XenseSim-g1-ps-code-review.md)。

`task_config/xenseps.profile.json` 中：

- 采集只需要 `width_px`、`height_px`、`width_m`、`near_m`、`far_m`、`hz` 和两指的 `case_from_camera`。外参为列向量约定的 4×4 矩阵：将相机局部坐标变换到 WS 指尖壳体坐标；长度单位为米。相机沿局部 −Z 投射正交射线。深度输入尺寸使用厂商求解器的栅格尺寸。
- 回放另需 `rest_depth_m`、`clip_min_m`、`clip_max_m`、`scale`、`nstep`，以及每指的 `fem_file`、`calibrate_file` 和完整 `fem_options`。NPZ 相对路径从 JSON 所在目录计算。FEM 选项直接传给 XenseSim，需按厂商参数及轴顺序填。模板的 null 不会自动替换成 WS 值。
- 每个命中像素按 `clip(depth_m - rest_depth_m, clip_min_m, clip_max_m) * scale` 编码；未命中由 `hit_mask` 置零。厂商接口标注输入为 mm，负值表示侵入；需用 PS 参考输入验证实际缩放和方向。若 PS 使用其他投影或编码，需修改采集或回放逻辑。
- 调整回放配置可以重用同一份 v2 采集。变更相机参数、两指外参或采样频率时需重新采集。旧 WS 数据和缺少命中掩码、物理步长的旧 PS 数据不能迁移到 v2。

在 UniVTAC 根目录执行。先填好对应阶段的配置（采集可先于资产到位）。第一条命令使用已激活的 UniVTAC / Isaac 5.1 环境，回放独立使用厂商 Python 3.10：

```bash
profile=task_config/xenseps.profile.json
run=results/ps-first
D="$PWD/.cache/xensesim45-v1.1.0"
ps_replay() {
  env QT_API=pyside6 QT_QPA_PLATFORM=offscreen PYTHONNOUSERSITE=1 \
    PYTHONPATH="$D/pip_prebundle:$D/sidecar-deps" /usr/bin/python3.10 \
    scripts/vendor_xenseps_replay.py --profile "$profile" "$@"
}
python scripts/vendor_ws_physics_probe.py --ps-profile "$profile" --output "$run" --seed 0
# 模型及回放参数到位后：
ps_replay --check
ps_replay "$run/vendor_ps/0.npz" "$run/ps.h5"
env LIBGL_ALWAYS_SOFTWARE=1 .cache/grasp-retry/visenv/bin/python \
  scripts/vendor_xenseps_video.py "$run" "$run/vendor_ps/0.npz" "$run/ps.h5" "$run/robot-and-touch.mp4"
```

HDF5 保留 step、time_s、采样率、物体、抓取结果和每指原生图像。后端若提供 depth、marker、force getter，脚本也会保存；force 单位仍需厂商确认。预检检查基础配置和归档角色，模型能否加载、参数是否匹配仍需运行厂商求解器。
