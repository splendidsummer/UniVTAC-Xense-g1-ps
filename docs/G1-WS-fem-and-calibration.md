# Xense G1-WS 有限元模型、光学标定与 UniVTAC 回放

这份文档记录 Xense G1-WS 两个 NPZ 的实际字段、厂商示例的相机和求解配置，以及在 UniVTAC 中运行双指触觉回放的方法。

## 厂商示例与 UniVTAC 流程

- **厂商示例：**Xense Robotics 为 Isaac Sim 4.5 提供的 `isaac_xensesim4.5_dist_v1.1.0.zip` 位于 `/home/holdon/Downloads/`。包内的 **Office USB Insert Demo** 让 Franka 用带两个虚拟触觉指尖的夹爪，将 USB 公头插入母座。在物理步回调里，它读取左右指尖的深度、相机世界位姿和 USB 公头世界位姿，并分别更新两个 `FemSensor` 实例。两个实例共用同一套 G1-WS 资产，但分别更新各自的接触形变。
- **数据读取：**厂商界面可以查看标记点与接触区域。源码列出了图像、深度、标记坐标和节点三维力的 getter，但示例中这段读取代码默认被注释；运行演示不等于自动记录这些数据。本文依据清单、资产和源码描述 USB 示例，没有安装或运行该演示。
- **UniVTAC 回放：**Isaac Sim 5.1 中运行的是 Franka 单臂抓取棱柱，不是 USB 插入。先记录同一回合中每只指尖的深度、相机位姿和接触物体位姿，再由独立的 Linux CPython 3.10 进程加载厂商编译模块，生成双指触觉。无需也不能假定厂商的 4.5 扩展可以直接加载到 Isaac Sim 5.1。

## 运行整条管线

在本机已登录的图形桌面中打开终端：

```bash
bash /home/holdon/Projects/UniVTAC/scripts/run_vendor_ws_pipeline.sh 0
```

`0` 是抓取任务的随机种子。不用手动激活 Conda。脚本在 `results/vendor-ws-probe/` 下为每次运行创建新目录，结束时打印 `Video:` 和 `Tactile data:` 的完整路径。更多运行环境和机器人配置见 [G1-WS 配置与运行流程](G1-WS-grasp-config-and-run.md)。

已有 seed 0 回合的记录为抓取成功，合成视频包含机械臂与左右指触觉，共 82 帧、30 fps：[同步视频](../results/vendor-ws-probe/pipeline-seed0-tedh1dgO/robot-and-touch.mp4) · [触觉 HDF5](../results/vendor-ws-probe/pipeline-seed0-tedh1dgO/vendor.h5) · [回合记录](../results/vendor-ws-probe/pipeline-seed0-tedh1dgO/episode.json)。

## `g1-ws.npz`：凝胶网格与有限元矩阵

本机[模型文件](../.cache/xensesim45-v1.1.0/pip_prebundle/xensim/assets/fem/g1-ws.npz)和下文的[标定表](../.cache/xensesim45-v1.1.0/pip_prebundle/xensim/assets/fem/g1-ws_table.npz)均与 ZIP 内原件逐字节一致。

| 字段 | 形状与类型 | 含义 |
| --- | --- | --- |
| `node` | `(2100, 3)`，`float32` | 2,100 个 XYZ 节点；每层 700 个，层高分别为 Z = 0、−1.5、−3。坐标跨度是 17.30 × 29.14 × 3.00。按模型的毫米尺度理解，这是凝胶网格范围，不是实物外壳尺寸。 |
| `elements` | `(1292, 8)`，`uint32` | 1,292 个八节点六面体，相邻两层之间各 646 个。 |
| `top_nodes` | `(700,)`，`uint32` | 感知表面的节点索引，均指向 Z = 0 的节点。 |
| `top_indices`、`top_vert_indices` | 各 `(646, 4)`，`uint32` | 表面四边形的连接关系；两组索引在本文件中逐项相同。 |
| `mesh_shape` | `(2,)`，`int32` | `[35, 20]`，是凝胶表面网格形状，不是相机分辨率或标记点数。 |
| `KF_*`、`MF_*` | 各为 `(6300, 6300)` 的 CSR 稀疏矩阵 | 6,300 个自由度 = 2,100 个节点 × 3。`KF` 存储 367,866 项（含显式零），`MF` 只存储 6,300 个对角项。两者均按 `data`、`indices`、`indptr`、`shape`、`format` 存储，`data` 为 `float64`，索引、行指针及形状为 `int32`。 |

忽略显式零后，`KF` 中底层 700 个节点的全部 2,100 个自由度，加上中层 1 个节点的 3 个自由度，对应的行只有对角线上的 `1`。这符合固定自由度的处理方式，但不是单独公开的边界条件配置。包中也没有可直接读取的杨氏模量、泊松比、密度或阻尼；不要把矩阵条目直接当作这些材料参数。

### 节点与单元示意图

**图 1：2,100 个节点的 XYZ 分布。** 直接从 `node` 绘制。右侧沿 Y 轴看，可分辨感知面、中层和底层；每层有 35 × 20 = 700 个节点。

![G1-WS 凝胶节点的三维散点图和侧视图](images/g1-ws/g1-ws-node-distribution.png)

**图 2：1,292 个六面体怎样连接节点。** 直接用 `elements` 的索引连接 `node` 中的点。左侧只画网格外侧可见的边；右侧放大单元 `#638`，数字是它的 8 个原始节点索引。两图均放大了 Z 方向，便于辨认层间结构。

![G1-WS 六面体网格和单元 638 的八个节点索引](images/g1-ws/g1-ws-hexahedral-mesh.png)

## `g1-ws_table.npz`：光学参考图与标定权重

| 字段 | 形状与类型 | 含义 |
| --- | --- | --- |
| `ref` | `(700, 400, 3)`，`uint8` | 光学参考图，形状为高 × 宽 × 通道，像素范围 37–226。厂商仿真接口没有明确标注 RGB 或 BGR。 |
| `weights` | `(60, 60, 18)`，`float32` | 标定权重，范围约为 −1.248 至 1.417。公开代码未说明两个 60 维轴分别对应什么物理量，也没有给出 18 个系数的逐项含义。 |

## 相机、深度编码与输出

这些运行参数不保存在两个 NPZ 里。厂商的 [`office_usb_insert.py`](../.cache/xensesim45-v1.1.0/xense/isaac/xense_peg_insert_tactile_office/office_usb_insert.py) 在第 200 行附近分别创建左右指的 `FemSensor`；从第 234 行起配置正交相机，宽 64 × 高 100、30 Hz，远裁剪面 5 mm。深度更新在第 129 行附近：以米为单位读取光轴深度，并使用 `clip(raw_depth_m - 0.005, -0.004, 0.001) * 500` 编码。编码后的数组与物体、指尖相机的世界位姿一起传给 `step(..., nstep=3)`，随后调用 `update()`。`nstep=3` 是求解子步参数，不是视频帧数。

[`extension.toml`](../.cache/xensesim45-v1.1.0/config/extension.toml) 管理扩展入口和依赖，不定义 G1-WS 的网格、标定或相机参数。UniVTAC 的 [`vendor_ws_replay.py`](../scripts/vendor_ws_replay.py#L47) 指定实际加载的两份资产，并按同样的深度规则回放。

| 数据 | 单指、单帧形状 | 说明 |
| --- | --- | --- |
| 凝胶表面网格 | `35 × 20` | 几何节点布局，不是成像分辨率。 |
| `depth_mm` | `(100, 64)` | 触觉深度，高 × 宽；与原始相机深度数组同形，但不是原始光轴距离。 |
| `image_native` | `(700, 400, 3)` | 触觉光学图像，维持厂商通道顺序。 |
| `marker_native` | `(20, 11, 3)` | 标记数据；不要把它当作凝胶网格的节点输出。 |
| `force_native` | `(700, 3)` | 700 个表面节点的三维模型力。单位未公开，不能标成牛顿，也不代表实测夹持力。 |

输出形状也见[本机运行记录](../.cache/xensesim45-v1.1.0/verified-runtime.txt)。本流程的 HDF5 将各输出按帧和指尖组织，并保留步号、时间与指尖名称。

## 适用范围与 GS-PS-01 缺项

- **发行包已提供 G1-WS 数据。** `xensim/assets/fem/` 中只有 `g1-ws.npz`（有限元模型）和 `g1-ws_table.npz`（光学标定表）。G1-WS 的相机配置和深度编码写在厂商示例的 Python 源码里，不在这两个 NPZ 或 `extension.toml` 中。
- **未找到 GS-PS-01 对应的数据。** 在这份发行包里，没有找到可确认为 GS-PS-01 专用的 FEM 模型、光学标定表、相机参数或深度编码规则。若要接入 GS-PS-01，应向厂商索取这些资料，或请厂商确认哪些 G1-WS 设置可以复用。现有 STEP 只描述外壳几何，不能提供这些仿真输入。
- **已验证的流程只覆盖 Franka 单臂、G1-WS 双指。** 左右指共享同一套 G1-WS 资产，各自维护 `FemSensor` 实例和变形历史。包内未找到可直接运行的 GENtO 双臂四指场景。
