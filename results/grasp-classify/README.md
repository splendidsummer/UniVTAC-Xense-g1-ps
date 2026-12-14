在这台机器上重跑机械臂抓取示例：

    bash /home/holdon/Projects/UniVTAC/results/grasp-classify/run.sh

每次运行都会打印一个新的输出目录。脚本使用本机的 UniVTAC Conda 环境和 Isaac Sim 5.1，以 120 Hz 运行 grasp_classify 的原始动作与成功判定；一次没有成功时会尝试下一个种子（至多六轮）。任务按原例在夹爪保持闭合时检查目标位置和姿态，不包含松爪后的稳定性测试。

输出包括 success.json（成功回合的最终位姿）、seed-N.h5（每两个物理步记录的姿态、关节和左右指尖凝胶节点）、grasp.mp4（三个视角的半速回放）及 preview.jpg。回放使用项目的 USD 模型和记录的位姿，通过 OpenGL 离线绘制。当前主机上 NVIDIA R595 与 Isaac Sim 5.1 的 RTX 渲染存在兼容问题，此启动方式关闭了原生光学相机，不输出原生 RGB、深度或 GelSight 触觉图像。

可独立复核成功回合，将下面命令末尾的目录替换为对应的输出目录：

    /home/holdon/Projects/UniVTAC/.cache/grasp-retry/visenv/bin/python /home/holdon/Projects/UniVTAC/results/grasp-classify/verify.py /home/holdon/Projects/UniVTAC/results/grasp-classify

本次成功回合的双指触觉回放在 tactile.mp4。左侧为同步抓取特写，中、右分别是两个指尖的凝胶形变。使用 TacEx 的原生凝胶表面网格，逐帧对齐壳体附着节点，以接触前（step 22）为参考，计算沿表面法向朝内的位移，单位为毫米。两侧共用色标；节点间的颜色由插值得到，不表示压力或触觉 RGB。要从已保存了 grasp.mp4 的输出目录重新绘制：

    /home/holdon/Projects/UniVTAC/.cache/grasp-retry/visenv/bin/python /home/holdon/Projects/UniVTAC/results/grasp-classify/render_tactile.py /home/holdon/Projects/UniVTAC/results/grasp-classify
