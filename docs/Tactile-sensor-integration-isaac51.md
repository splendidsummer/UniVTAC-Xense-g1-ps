# 在 UniVTAC 中接入新的触觉传感器

新增一种触觉传感器意味着：给定物体相对于指尖的接触，同一个仿真步能生成这个型号的触觉观察量。改 YAML 只能选择已有型号。以下以可追踪的 XenseWS 为例，再把同一条链用于 GENtO 双臂、两只 XTac 从爪和四个新的 GS-PS-01 指尖。

本机源码：UniVTAC / isaac51 / d541e556　　gsps01 是文中建议的新标识，目前不可直接运行。

### 从真实型号到一次可验收的仿真

| 顺序 | 要交付什么 | 通过后再继续 |
| --- | --- | --- |
| 1　确定坐标和输出 | 定义型号、安装面与朝外法线、相机坐标、长度单位、输出键及采样时间。 | 写下“一根指定手指受到已知位置和方向的压入，应在哪幅图上看到什么”。 |
| 2　制作传感器资产 | 外壳 USD、可变形凝胶、相机及其相对位姿；准备对应型号的光学或标记数据。 | 能加载单指 USD；检查四面体、自由面、固定面及相机视野。 |
| 3　建立单指模型 | 组装材料、附着与相机，接入光学或标记算法。在单指台架运行压头。 | 空载、偏心轻压、切向滑动、释放依次可辨；不支持的输出显式关闭。 |
| 4　注册并装到机器人 | 接入配置分派与机器人装配。每根手指独立绑定壳、凝胶、相机与通道名。 | 运行时类型、通道数、相机与指尖的相对位姿均正确。 |
| 5　运行任务并同步记录 | 记录物体与手指位姿、机器人画面、各指触觉和时间基准；保存配置版本。 | 同一接触出现在正确画面、正确手指和正确时刻。 |
| 6　对照实物与导出 | 在未参与拟合的接触上比较位置、方向、释放；若要力值，单独对照同步测力。 | 标明每项是仿真输出、实测还是尚未标定，再导出训练数据。 |

### 本项目已经有的起点

XenseWS 在本分支已有工厂、Franka 双指装配及光学配置，可用来学接线。GS-PS-01 已找到厂商外壳 STEP；它能支持机械装配，不能给出凝胶刚度、镜头标定、LED 响应或压入力。只有外壳时，交付物应写作“已装配几何”，不应宣称完成了光学仿真。

查源码：[GS-PS-01 官方外壳 CAD](https://docs.xenserobotics.com/docs/latest/hardware/sensor-models/#gs-ps-01) · [G1 v0.4.7 指尖规格](https://xenserobotics-ai.github.io/XTac-UMI-G1-Docs/v0.4.7/product/specs/) · [UniVTAC 源码入口](https://github.com/univtac/UniVTAC/blob/d541e5568227ca3b66104d294f63c80acad7c52c/envs/sensors/tactile.py#L251)

## 先用现有 XenseWS 跑通配置入口

在本机 isaac51 分支，选择 env_settings.sensor_type=xensews 会让原生任务使用 Franka 和左右两个 WS 指尖。第一步只需切换配置，无需安装 Xense 实机 SDK。这里的 WS 与 XTac-UMI G1 实物指尖 GS-PS-01 是不同型号。

本机示例：grasp_classify　　以下命令保持原始 demo.yml 不变

### 先验证配置

进入仓库并启用现有环境。下面的命令只解析配置，不启动 Isaac、不写数据。

```bash
cd /home/holdon/Projects/UniVTAC
source /home/holdon/miniconda3/etc/profile.d/conda.sh
conda activate UniVTAC
```

```bash
python - <<'PY'
from envs.utils.env_parser import load_task_config, timing_plan
cfg, _ = load_task_config("demo", ["env_settings.sensor_type=xensews"])
t = timing_plan(cfg, "collect")
print(cfg.env_settings.sensor_type, t.physical_hz, t.save_hz, t.video_hz)
PY
```

**本机实测：**xensews 120 60 60。依次是传感器类型、物理频率、保存频率和视频取帧频率；这一步尚未创建传感器。

### 用一个种子试跑原生任务

在同一终端执行。命令只尝试 seed 0，输出写入单独目录；重复运行时请换一个新的保存目录。

```bash
python scripts/collect_data.py grasp_classify demo --headless \
  --gpu 0 --start_seed 0 --max_seed 0 --config-overrides \
  env_settings.sensor_type=xensews collect_settings.episode_num=1 \
  collect_settings.save_root_dir=data/ws_probe
```

若要长期使用，复制 task_config/demo.yml 为 task_config/demo_ws.yml，保留其余字段，只改下面这个已有键；启动时把位置参数 demo 换成 demo_ws，即可省略命令行的 sensor_type 覆盖。

```yaml
env_settings:
  sensor_type: xensews
```

不要在此分支写成顶层 sensor_type，也不要在 task_overrides 中另设冲突的 tactile_sensor_type。上游只正式支持 GelSight Mini 采集与评估；上面的 WS 命令是试跑入口，不保证生成成功回合。

查源码：[本分支 demo.yml](https://github.com/univtac/UniVTAC/blob/d541e5568227ca3b66104d294f63c80acad7c52c/task_config/demo.yml#L11) · [配置解析](https://github.com/univtac/UniVTAC/blob/d541e5568227ca3b66104d294f63c80acad7c52c/envs/utils/env_parser.py#L248) · [上游支持范围](https://github.com/univtac/UniVTAC/blob/d541e5568227ca3b66104d294f63c80acad7c52c/README.md#L122)

## 从配置到左右两个指尖

按下面四处读源码，可以从用户选择一直追到传感器实例。文件名均相对于 UniVTAC 仓库根目录。

**1　传入任务。**envs/utils/env_parser.py 的 build_task_env_cfg() 将 env_settings.sensor_type 写入 env_cfg.tactile_sensor_type，并由物理频率计算 sim.dt。

**2　选择机器人。**envs/_base_task.py 的 load_robot_and_sensors() 在 xensews 分支调用 create_franka_xensews_gripper()，把 sim.dt 作为传感器更新周期。

**3　装配指尖。**envs/robot/robot_cfg.py 加载含左右 WS 的 uipc_xense.usd，将 XenseWS_left / right 外壳和各自的 XenseWS_gelpad_left / right 配为 left_tactile 和 right_tactile。相机位于各自外壳下的 Camera。

**4　创建传感器。**envs/sensors/tactile.py 的 create_tactile_cfg() 分派到 create_xensews_cfg()；VisualTactileSensor 将 UIPC 可变形凝胶、附着约束和触觉相机组合起来。底层通用类名 GelSightSensor 本身不能用来判断型号。

### 哪些默认值真正生效

| 项目 | 本分支的 WS 设置 | 读取时注意 |
| --- | --- | --- |
| 相机和图像 | 320 × 240 像素（宽 × 高） | 10–30 mm 为相机裁剪范围。 |
| 更新周期 | 1/120 s（demo 物理步） | 视频按 60 Hz 取帧；本版原生 MP4 写入器固定 10 fps 播放。 |
| 标记模型 | 20 × 11，共 220 点 | 模型感知区 29.3 × 17.5 mm；相机到表面的模型参数为 24.5 mm。 |
| 光学模型 | GPU Taxim，CUDA，无阴影 | 使用 XenseWS/calibs/640x480；目录名不等于任务输出分辨率。 |
| 输出选择 | 工厂默认 camera_depth、tactile_rgb | 原生 BaseTask 还请求 marker_rgb、marker_motion。YAML 的 tactile 列表决定保存哪些观察量。 |

独立的 TacEx XenseWSCfg 有自己的默认值；在 UniVTAC 任务中，以 create_xensews_cfg() 和传入的任务参数为准。WS 分支没有接收 optical_backend；不要用它为 WS 切换 pix2pix。

查源码：[任务分派](https://github.com/univtac/UniVTAC/blob/d541e5568227ca3b66104d294f63c80acad7c52c/envs/_base_task.py#L296) · [Franka 装配](https://github.com/univtac/UniVTAC/blob/d541e5568227ca3b66104d294f63c80acad7c52c/envs/robot/robot_cfg.py#L204) · [WS 工厂](https://github.com/univtac/UniVTAC/blob/d541e5568227ca3b66104d294f63c80acad7c52c/envs/sensors/tactile.py#L191) · [TacEx 光学配置](https://github.com/univtac/UniVTAC/blob/d541e5568227ca3b66104d294f63c80acad7c52c/third_party/TacEx/source/tacex_assets/tacex_assets/sensors/xensews/xensews_cfg.py#L49)

## 实现新型号的单指模型

以目标标识 gsps01 为例。此页的目录名和函数名是建议新增的接口，不是仓库已有实现。模型就绪后才开放 YAML 选项。数据流是：物体／指尖相对位姿 → 接触与凝胶变形 → 相机深度／压入图和表面标记 → RGB 与点坐标 → 按时间保存。

### 准备型号专用资产

从 GS-PS-01 STEP 取得外壳及装配基准，先核对毫米与米的换算。把真实接触面建成可变形凝胶，为凝胶生成四面体网格，分别标出底部固定点和外侧感知面。把相机装在壳体坐标中，定义朝向、内参、裁剪距离及未加载时的表面深度。用侧视图先确认压头接触的是凝胶，而不是穿过外壳。

型号级参数与逐指参数分开记录。前者包含几何及材料模型，后者可包含序列号、空载图、标记参考位置和图像矫正。可以复用有依据的求解器或 Taxim 算法；不得把 WS 的 220 点、光学校准包或材料参数当作 GS-PS-01 的实测值。缺光学数据时，可以先验收凝胶位移，但不要填充假的触觉 RGB。

### 在 TacEx 和 UniVTAC 接线

**TacEx 层。**在 tacex_assets/sensors/<型号>/ 定义配置，在其 data/Sensors/<型号>/ 放入相应资产。光学由 optical_sim_cfg 指定，标记由 marker_motion_sim_cfg 指定；两个配置的 simulation_approach_class 选择实现。沿用同一种算法不要求另写渲染器，但需传入新型号数据；若使用 FEM 标记，没登记的网格有自动识面回退，须验证其约束点与自由面是否正确。

**工厂层。**在 envs/sensors/tactile.py 实现 create_gsps01_cfg(...)，返回含 sensor_cfg、gelpad_cfg、gelpad_attachment_cfg 的 TactileCfg。扩充 create_tactile_cfg 的类型声明和分支，透传实例名、路径、采样周期及 data_type；附着目标必须是真正的物理刚体。缺少标记或 RGB 时，同时调整 task_overrides.tactile_data_types、observation_settings.tactile 和视频面板。

```python
# 拟新增的工厂分支，示意；目前仓库中不存在。
if sensor_type == "gsps01":
    return create_gsps01_cfg(
        prim_path=prim_path, gelpad_prim_path=gelpad_prim_path,
        gelpad_attachment_body_name=gelpad_attachment_body_name,
        gelpad_attachment_prim_path=gelpad_attachment_prim_path,
        name=name, update_period=update_period, data_type=data_type,
    )
```

单指台架只用一块凝胶、一个相机和一个已知几何的压头。记录空载、中心与偏心压入、切向滑动和释放。核对接触位置、标记方向和零面；另留一次斜边或反向滑动做验收。缺少某模态的数据时，明确报告缺项，不回退成 WS。

查源码：[TacEx 后端分派](https://github.com/univtac/UniVTAC/blob/d541e5568227ca3b66104d294f63c80acad7c52c/third_party/TacEx/source/tacex/tacex/gelsight_sensor.py#L63) · [FEM 表面索引](https://github.com/univtac/UniVTAC/blob/d541e5568227ca3b66104d294f63c80acad7c52c/third_party/TacEx/source/tacex/tacex/simulation_approaches/fem_based/sim/tactile_sensor_sapienipc_modified.py#L99) · [TactileCfg](https://github.com/univtac/UniVTAC/blob/d541e5568227ca3b66104d294f63c80acad7c52c/envs/sensors/tactile.py#L32)

## 把单指接到双臂并完成一次采集

这里有两个独立选择：机器人决定关节和控制器，传感器型号决定每根手指怎样生成触觉。首次接入可先在一个指尖验证；只在装配与输出映射都验证后，才切换到双臂抓取。

### 装配和任务分派

在 envs/robot/robot_cfg.py 增加机器人装配函数；在 envs/_base_task.py 的 BaseTaskCfg 及 load_robot_and_sensors() 接入选择。给每个实例指定壳体 prim、凝胶 prim、附着刚体和唯一实例名。将经验证的压入控制范围登记到 SAFE_PRESS_DEPTH_LIMIT_MM；该值是毫米，不是牛顿。

envs/robot/robot.py 当前用传感器型号推断 Franka，并写死 Panda 手部和关节名。对 GENtO，应独立选择机器人、配置两臂关节、夹爪开合/从动关系、末端坐标和规划器适配；不要仅把 gsps01 加到 Franka 列表。使用 envs/collect.py 等有型号专属抓取分支的任务时，再补相应控制逻辑。

建议分别命名 left_tactile_left、left_tactile_right、right_tactile_left、right_tactile_right。原生视频默认只取 left_tactile 和 right_tactile；可用 task_overrides.video_panels 配齐相机和四指。TactileManager 和 HDF5 已可按唯一名遍历保存。keep_contact 的深度早停、夹爪开合及自适应控制仍须按每只夹爪的两指分组。单独轻触一指，确认只有对应通道响应，左右图没有镜像错误。

```yaml
env_settings:
  sensor_type: gsps01
task_overrides:
  video_panels: ["camera:head:rgb", "tactile:left_tactile_left:rgb_marker",
    "tactile:left_tactile_right:rgb_marker", "tactile:right_tactile_left:rgb_marker",
    "tactile:right_tactile_right:rgb_marker"]
```

### 按一条时间轴导出并验收

在新配置 task_config/demo_gsps01.yml 保留完整 demo 结构，合并上方片段（假设 head 相机和四指 rgb_marker 均可用）。配置解析器已接收字符串，无需改 schema。待新型号和双臂任务都已实现，使用第 2 页的启动命令，将任务名和配置名改为新任务与 demo_gsps01；启动时断言各实例的实际型号、挂载路径和通道数。

每帧关联物理步号或仿真时间，保存同一步的机器人画面、四路触觉、关节和物体位姿。挑出接触前、首次接触、稳定夹持、释放四个时刻做并排视频。验收时比较每指触点位置、滑动方向、释放残差及接触起止时间；不要仅以夹起物体判定传感器通过。

若面向背包 v0.4.7 或 TacVerse，先保留仿真原始输出，再按训练目标导出四路 700 × 400、30 fps；按仿真时间而非原生预览 MP4 的播放时间对齐；使用逐指标定，已矫正图不要再矫正。RGB 与位移足以验收图像链，牛顿值还需要标定和同步独立测力；仅重放位姿时，还需明确没有力反馈闭环。

查源码：[机器人绑定](https://github.com/univtac/UniVTAC/blob/d541e5568227ca3b66104d294f63c80acad7c52c/envs/robot/robot.py#L31) · [压入阈值](https://github.com/univtac/UniVTAC/blob/d541e5568227ca3b66104d294f63c80acad7c52c/envs/_base_task.py#L329) · [视频通道选择](https://github.com/univtac/UniVTAC/blob/d541e5568227ca3b66104d294f63c80acad7c52c/envs/_base_task.py#L618) · [深度早停](https://github.com/univtac/UniVTAC/blob/d541e5568227ca3b66104d294f63c80acad7c52c/envs/_base_task.py#L745) · [MP4 编码帧率](https://github.com/univtac/UniVTAC/blob/d541e5568227ca3b66104d294f63c80acad7c52c/envs/utils/data.py#L248)

## 如何判断触觉图真的来自 XenseWS

本次已在 CPU 上核实配置解析、Franka USD 左右相机和凝胶节点。未重新运行原生 RTX 采集，本机此前有 Isaac Sim 5.1 与 R595 的 RTX 崩溃记录；即使使用 --headless，原生采集器仍会启用相机。

**确认运行时型号。**在已初始化任务中执行下段；应输出两行，分别为 left_tactile、right_tactile，型号均为 xensews，标记阵列均为 (20, 11)。仓库的 smoke_isaac51.py 写死了 gsmini，不能用它证明 WS 已加载。

```python
for name, tip in task._tactile_manager.tactiles.items():
    model = tip.sensor.cfg.marker_motion_sim_cfg
    print(name, model.sensor_type, model.marker_shape)
```

**确认触觉响应。**按XenseWS 单种子命令成功采集时，视频位于 data/ws_probe/grasp_classify/demo/video/0.mp4，同目录树的 hdf5/0.hdf5 含 tactile/left_tactile 与 tactile/right_tactile。看同一帧的机器人和两指：空载作参考；压住时 rgb_marker 的接触区应随物体边缘变化；释放后应接近参考。marker 是点坐标；depth 是相机距离，press_depth 是压入量（均为 mm），都不是牛顿。

**若只有背景。**这版高度图使用“近裁剪面＋凝胶厚度”作零面，即 10 + 2.168 = 12.168 mm；Franka USD 静态外表面点在相机坐标中约为 25.1 mm。若相机实际看到该表面，轻压可能仍被截为零。先对比空载和压住时的原始 depth，再判断零面；不要靠调颜色或增大夹持力修图。

本机还独立运行了 WS 的 Taxim 光学模型：给定空载与合成 1 mm 压痕，320 × 240 RGB 最大通道差为 97/255。这只验证光学后端对输入有响应，不能证明原生相机或接触力正确。

### 已有的四指回放示例

![GENtO 四指 WS 仿真在 4.00 s 的接触帧](../../gento-xense-sim/results/xense-ws/xense-ws-loaded.jpg)

4.00 s 同步帧：左为 GENtO 双臂与夹爪，右为四个虚拟 WS 的光学图、标记和位移。这是本机另行装配的 FEM 回放，凝胶反力未回传，没有校准力值；不是原生 Franka 试跑或 GS-PS-01 实拍。

查源码：[观察量与单位](https://github.com/univtac/UniVTAC/blob/d541e5568227ca3b66104d294f63c80acad7c52c/envs/sensors/tactile.py#L355) · [高度图零面](https://github.com/univtac/UniVTAC/blob/d541e5568227ca3b66104d294f63c80acad7c52c/third_party/TacEx/source/tacex/tacex/gelsight_sensor.py#L669)

本机示例：[四指同步视频](../../gento-xense-sim/results/xense-ws/xense-ws-grasp.mp4) · [回放方法与限制](../../gento-xense-sim/results/xense-ws/README.md)。
