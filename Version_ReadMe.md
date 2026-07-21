feat(ekf): 磁力计故障容错，支持自动回退至 6 轴姿态估计

- 新增 valid_vector() 工具函数，检测传感器原始数据是否有效
- 新增 init_quaternion() 工具函数，磁力计有效时用 am2q，
  无效时自动回退至 acc2q（仅加速度计初始化）
- EKF 初始化阶段自动检测磁力计可用性：
  可用 → 9 轴模式（mag ↔ numpy.zeros(3)），含 m_ref 参考向量
  不可用 → 6 轴模式（mag=None），仅陀螺仪+加速度计
- EKF update 阶段逐帧判断磁力计数范数，无效时传 mag=None
  避免 ValueError 崩溃
- 新增 --no-mag 命令行参数，可强制禁用磁力计
- 终端打印和图表标题中增加 mag=ON/OFF 状态标识
- 移除 imu_ekf_rpy.py 中未使用的 math 导入
- plot_imu.py 数据记录增加 acc_norm 列

影响文件：imu_ekf_rpy.py, plot_imu_ekf_rpy.py, plot_imu.py

注意：磁力计不可用时，yaw 角无绝对参考，将因陀螺零偏残差积分
而持续漂移，此为 6 轴 IMU 物理极限，非滤波算法问题。

版本解释

版本要点	说明
问题背景	磁力计返回全零数据，导致 am2q 除零产生 NaN、EKF 内部 ValueError 崩溃
解决策略	参考 plot_imu_ekf_box.py 的成熟处理模式，在初始化、校准、运行时三个环节做磁力计可用性检测
向下兼容	磁力计正常的 IMU 行为不变，自动走 9 轴融合路径
6 轴模式限制	roll/pitch 正常（有重力参考），yaw 会漂移（无绝对参考，仅陀螺积分）
--no-mag 参数	即使磁力计有数据，也可主动强制禁用以测试 6 轴行为
 