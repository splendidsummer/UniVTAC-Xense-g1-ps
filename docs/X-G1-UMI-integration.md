# X-G1 UMI 夹爪与 G1-PS 触觉

本分支包含独立的固定基座夹爪探针。它加载 Xense TacCap G1 从夹爪的 USD，用右侧关节驱动、左侧 Mimic 同步开合。不修改原 UniVTAC Franka 任务或其默认传感器。此入口还未将夹爪装到 Franka 手腕，也没有运行抓取策略。

## 资产来源

[`assets/embodiments/xg1_umi/`](../assets/embodiments/xg1_umi/) 包含 Xense Robotics 的 [XTac-UMI-Description 版本 5e7e7db](https://github.com/XenseRobotics-AI/XTac-UMI-Description/tree/5e7e7dbfff6b6e8f9bb547e79a64448ccdca4c6c) 的完整 USD 目录（包含带安装座的版本）及网格。保留了 [MIT 许可证](../assets/embodiments/xg1_umi/LICENSE)、[厂商声明](../assets/embodiments/xg1_umi/NOTICE.md)和 [robosuite 许可证](../assets/embodiments/xg1_umi/LICENSES/robosuite.txt)。更晚的 CAD 派生版本没有纳入本分支，其来源说明写明再分发权限仍未确认。

## 检查和运行

在仓库根目录，先验证网格引用和两指链接。第一条命令只需安装 OpenUSD Python 绑定及 NumPy；第二条需要已配置的 Isaac Sim 5.1 环境。

```bash
python scripts/xg1_umi_probe.py --check
python scripts/xg1_umi_probe.py
```

## 接 G1-PS

复制并填写 [X-G1 UMI PS 配置模板](../task_config/xg1_umi_ps.profile.json)，保留 `mechanical_fixture: "xense-xg1-umi"`。左右 `case_from_camera` 是各自指尖链接坐标系下的相机外参（米、列向量约定，沿相机 −Z 发射正交射线）。相机尺寸、裁剪距离和采样率由 PS 配置提供；若采样率不能整除物理频率，使用 `--physics-hz` 指定合适的频率。不要使用 WS 外参或用光学输出尺寸代替深度输入尺寸。

```bash
python scripts/xg1_umi_probe.py --profile task_config/xg1_umi_ps.profile.json --capture results/xg1-umi/depth.npz
```

探针在开合时读取两个指尖的实时世界位姿，并对静止的虚拟立方体采集深度和命中掩码。`--target-center-m X Y Z` 和 `--target-size-m` 可调整射线目标；它不参与接触动力学。输出标记为 `probe`，不是抓取成功记录。

得到厂商 PS 专用 FEM、光学标定表及深度编码后，用 [独立 Python 3.10 回放环境](XenseSim-g1-ps-handoff.md#本地-univtac-的-ps-回放入口)运行 `scripts/vendor_xenseps_replay.py --profile task_config/xg1_umi_ps.profile.json results/xg1-umi/depth.npz results/xg1-umi/ps.h5`。回放拒绝夹爪配置不匹配的采集。仓库里的刚体网格不含 PS 凝胶模型或光学数据，无法用来替代厂商参数。
