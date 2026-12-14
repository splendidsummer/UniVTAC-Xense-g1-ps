# UniVTAC 双指抓取示例：G1-WS 配置与运行流程

这份说明对应本机的 `run_vendor_ws_pipeline.sh`：Franka 用两根 WS 指尖抓取棱柱，随后由 Xense 厂商的 G1-WS 模型按同一回合的位姿和深度生成触觉。这不是厂商的 USB 插入示例，也不是 GENtO 四指或 G1-PS 仿真。

## 运行与查看结果

在已登录图形桌面的终端中运行。脚本会自行选择环境；末尾的 `0` 是抓取任务的随机种子，不是传感器型号。

```bash
cd /home/holdon/Projects/UniVTAC
bash scripts/run_vendor_ws_pipeline.sh 0
```

每次运行都会在 `results/vendor-ws-probe/` 下创建新目录。结束时，终端的 `Video:` 指向机器人与两指触觉的同步视频，`Tactile data:` 指向 HDF5。已有 seed 0 回合可以直接查看：[同步视频](../results/vendor-ws-probe/pipeline-seed0-tedh1dgO/robot-and-touch.mp4) · [触觉数据](../results/vendor-ws-probe/pipeline-seed0-tedh1dgO/vendor.h5) · [回合记录](../results/vendor-ws-probe/pipeline-seed0-tedh1dgO/episode.json)。

## 型号在哪里选

**这是两处独立配置：机器人侧选择 UniVTAC 的 `xensews` 指尖装配，触觉图像侧加载 Xense 厂商的 `g1-ws` 模型。**

| 配置层 | 本例的设置 | 实际作用 |
|---|---|---|
| UniVTAC 机器人 | [抓取脚本第 59 行](../scripts/vendor_ws_physics_probe.py#L59) 的 `run()` 直接设置 `cfg.tactile_sensor_type = "xensews"`、`cfg.vendor_ws_actor = "task:prism"` | [机器人配置](../envs/robot/robot_cfg.py)中的 `create_franka_xensews_gripper()` 装配 Franka 左右 WS 指尖；深度采集针对本次抓取的棱柱。脚本直接创建 `TaskCfg()`，只改 `task_config/demo.yml` 不会切换这个示例。 |
| Xense 触觉模型 | [触觉回放脚本第 49 行](../scripts/vendor_ws_replay.py#L49) 的 `main()` 为每个指尖创建独立的 `xensim.core.FemSensor` | `fem_file` 加载 G1-WS 有限元模型，`calibrate_file` 加载配套标定表。这两份文件决定使用哪套厂商模型；HDF5 中的型号标签只记录这一选择。 |

下面是回放脚本中决定型号的构造调用（省略循环）。`PROJ_DIR` 来自厂商的 `xensim` 包：

```python
data = Path(PROJ_DIR) / "assets/fem"
sensor = FemSensor(
    fem_file=str(data / "g1-ws.npz"),
    calibrate_file=str(data / "g1-ws_table.npz"),
    depth_size=(64, 100),   # 深度输入：宽 64，高 100
    visible=False,
    title=str(name),        # left_tactile 或 right_tactile
)
```

模型在本机的 `.cache/xensesim45-v1.1.0/pip_prebundle/xensim/assets/fem/`。两根手指共享同一套模型文件，但各自的传感器实例、位姿、深度和变形历史独立。

## 从一次抓取到同步视频

1. **运行物理任务。** [启动脚本](../scripts/run_vendor_ws_pipeline.sh)在 UniVTAC 的 Python 3.11 / Isaac Sim 5.1 环境运行 `grasp_classify`。保留 UIPC 凝胶和附着约束；此示例关闭原生 RTX 触觉图像读取。
2. **记录接触几何。** [深度采集代码第 81 行](../envs/sensors/vendor_ws_capture.py#L81) 从每根手指发出正交射线，只与选中物体的当前表面三角形求交。以 30 Hz 记录光轴距离（米），视窗宽 19.5 mm、远裁剪面 5 mm；未受压胶面被放在这个远平面。安装坐标是仿真的约定，并非实机外参。原始深度、相机和物体世界位姿、步号及仿真时间写入 `vendor_ws/<seed>.npz`；相同步号的机器人状态写入 `robot_state.npz`。
3. **回放给厂商模型。** 独立的系统 Python 3.10 进程加载厂商 4.5 发行包的二进制。每根手指按时间顺序执行下段代码；`obj` 和 `cam` 由世界位姿（位置 xyz，四元数 wxyz）转换得到。`nstep=3` 是传给模型的子步参数，不是视频帧数。

   ```python
   depth = np.ascontiguousarray(np.clip(raw_m - 0.005, -0.004, 0.001) * 500,
                                dtype=np.float32)
   sensor.step(obj, cam, depth, nstep=3)
   sensor.update()
   ```

4. **写数据并合并画面。** 厂商输出写入 `vendor.h5`。机器人和触觉各自从本回合渲染，再合并为 `robot-and-touch.mp4`。脚本核对机器人步号、时间与输入记录对应，并检查视频帧数和 30 fps。触觉求解发生在抓取轨迹记录之后，所以厂商模型计算的力没有反馈给机械臂。

## 核对输出

已记录的 seed 0 回合抓取的是 `plain_prism`，任务判定为 `success`；[回放日志](../results/vendor-ws-probe/pipeline-seed0-tedh1dgO/xensesim.log)记录左右指各 82 帧。[实际输出 vendor.h5](../results/vendor-ws-probe/pipeline-seed0-tedh1dgO/vendor.h5) 中记录了 `backend=xensim.core.FemSensor`、`model=g1-ws`。**本次没有加载 G1-PS 模型；只改配置名称或视频标签不会改变实际加载的模型。**

以下四个数据集的前两维为时间和指尖，指尖顺序读 `pad_names`：

| 数据集 | 该回合数组形状 | 含义 |
|---|---|---|
| `image_native` | `(82, 2, 700, 400, 3)` | 厂商光学图的原始数组顺序；通道未经 RGB/BGR 标定。与 64 × 100 的深度输入是两种数据。 |
| `depth_mm` | `(82, 2, 100, 64)` | 回放程序保存的厂商深度输出；原始相机输入另存于 NPZ 的 `depth_m`。 |
| `marker_native` | `(82, 2, 20, 11, 3)` | 每指 20 × 11 个标记点的厂商原始输出。 |
| `force_native` | `(82, 2, 700, 3)` | 每指 700 个节点的三分量输出。厂商示例未注明力单位，不能把它当作夹持力的牛顿真值。 |

从仓库根目录执行下面的只读命令，可核对已有回合。检查新运行时，把文件名换成终端 `Tactile data:` 打印的路径。

```bash
/home/holdon/miniconda3/envs/UniVTAC/bin/python - <<'PY'
import h5py
path = "results/vendor-ws-probe/pipeline-seed0-tedh1dgO/vendor.h5"
with h5py.File(path, "r") as f:
    print(f.attrs["backend"], f.attrs["model"], f.attrs["runtime"])
    print(f["pad_names"].asstr()[:].tolist(), len(f["step"]))
    for key in ("image_native", "depth_mm", "marker_native", "force_native"):
        print(key, f[key].shape)
PY
```

本例的预期型号是 `g1-ws`。如果目标是换成 PS，需另外提供兼容的 PS 有限元模型、标定表及相机输入约定，见 [G1-PS 替换说明](XenseSim-g1-ps-handoff.md)。
