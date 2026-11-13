RoboRigo URDF 交付说明
日期：2026-11-07

使用文件：urdf/roborigo.urdf
请保留整个目录，尤其是 meshes 目录；不要只拷贝单个 URDF。
预览图：preview.png
关节映射：joint_mapping.csv

一、此次修改
本版由 edu3_nqj07.SLDASM 当前装配和 nqj19 导出生成，以上一版已经修正的
student_nqj18_execution_contract R3 为参考，保留其语义关节名称、运动方向和限位。
当前 CAD 的质量、质心、惯量、网格重新提取，未把旧版惯量直接覆盖到新结构。

左右髋部 roll 电机改为与膝盖相同的 25 Nm 配置：
left_thigh_roll_joint / right_thigh_roll_joint（SW joint_2 / joint_8）。
effort = 25 Nm；velocity = 24 rad/s；damping = 0.0432；friction = 0.51。
后三项沿用上一版同型号膝盖电机参数，属于模型参数继承，并非本次重新辨识。
这里使用上一版 URDF 的物理 10/25 Nm 约定，没有套用训练配置的 20/50 Nm 放大值。

两个新结构材料按每件 75 g 的 CAD 设置计入，左右新版电机和结构组件各约 435 g。
电机壳体所属刚体是 left/right_thigh_pitch_link，驱动的关节是下一级 hip roll，
这是串联关节的装配分组关系，不是把电机升级到了错误的关节。

二、修正内容
1. 22 个刚体全部按当前 CAD 重算质量、质心和完整惯量矩阵，含平行轴贡献。
2. 补回原导出遗漏的两个万向节卡扣 -4 / -5，归入 link_4 / left_knee_link；
   质量和网格均补齐。83 个有效零件实例全部覆盖，无遗漏、无重复计重。
3. 恢复上一版已修正的 5 个关节轴向及全部 21 个关节非零限位。
4. 根坐标系从本次误用的 Origin_global 恢复到上一版机身基准，利用两个髋轴
   和腰轴三处未改变的 CAD 基准交叉定位；所有关节原点用当前 CAD 坐标精确计算。
5. 22 个网格重新导出为标准二进制 STL，单位米，按各自 link 坐标系放置。
6. 对比 R3 时确认其非零惯量交叉项仍沿用 CAD 惯性积的符号，本版转换为 URDF
   张量约定。用 6 个单零件网格独立体积分验证，最大误差约
   0.1066%（包含网格离散误差）。
   因此不能把旧版交叉项原样拷贝；原旧版文件未修改。

三、与上一版对照
上一版 R3 总质量：9.245482017 kg
本版总质量：     9.547509587 kg
质量增加：       302.02757 g
增加来自左右换装组件，每侧约 151.014 g；其他刚体质量、质心及惯量对角项一致
（数值精度内）。交叉项符号修正不代表这些部件发生结构变更。

四、核验结果
已通过：22 link / 21 joint 连通树、83 个有效 CAD 实例完整覆盖、所有网格路径、
标准 STL 文件长度与有限坐标、正质量、惯量正定及物理可实现性。
逐零件旋转+平行轴聚合与 SolidWorks 直接选组计算交叉核对：全部 22 组通过。
URDF 零姿态汇总质量、质心、完整惯量与 CAD 整机值一致（浮点误差量级）。
MuJoCo 4.0.0 直接从最终文件成功加载，21 关节、22 碰撞网格；
保留固定根节点的核验模式下为 23 body（包含 world），22 个刚体惯量全部保持。
零姿态及 10 个限位内抽样姿态的运动学计算正常，广义质量矩阵均正定。
这些验证是模型文件的离线核验，不代表行走策略或实机步态已经验证。

五、继续训练时沿用的约定
差分踝仍是上一版的等效 pitch/roll 表达；真实两电机耦合、非线性 IK/FK 和电机
侧约束由原训练/部署运行时处理，本文件不替代差分踝运行时。
本版保留上一版的 CAD mesh 碰撞方案，没有擅自切换四点球接触训练配置。
新结构的实际运动余量需由装配/实测确认；本版限位延续上一版已使用的范围。

六、留存依据
manifest.json：源文件、参考文件、最终 URDF 和网格哈希。
evidence/cad_mass_properties.json：本版每个刚体的质量、质心、惯量。
evidence/validation_static.json：CAD、整机和上一版逐项比较。
evidence/validation_mujoco.json：实际引擎加载与惯量核验。
evidence/validation_inertia_sign_geometry.json：交叉项符号独立几何核验。
evidence/cad_component_properties.json / cad_coordinate_frames.json：CAD 原始证据。
evidence/reference_nqj18_R3.urdf：本次用于对照的旧修正版快照（网格不随快照附带，
不是另一个待使用的新版入口）。脚本作为生成与核验过程记录保留，含原工程路径。

原 SolidWorks 装配、原始导出和旧训练发布文件均未覆盖。
最终 URDF SHA256：1f6aeb7ada85f31ad0705b7e58523abe0ac4dd22f18083a3567ce8485bacbf73
