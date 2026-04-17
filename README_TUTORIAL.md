# fp_sim Tutorial

这份文档的目标不是教你安装，而是教你真正理解现在这套项目：

- 它的数据流怎么走
- 每个模块在系统里扮演什么角色
- 为什么现在已经可以从“看到物体”走到“抓住并抬起”
- 如果你要接真实 FoundationPose，应该从哪里下手

建议你一边打开代码，一边按这份文档阅读。推荐阅读顺序：

1. `main.py`
2. `planning/grasp_planner.py`
3. `sim/robot.py`
4. `sim/camera.py`
5. `perception/pose_estimator.py`
6. `utils/transform.py`
7. `sim/env.py`
8. `sim/objects.py`

---

## 1. 现在这套 demo 到底在做什么

一句话版：

> 在仿真里放一个动态物体，用 RGB-D 相机观察它，估计它的 6D pose，生成多个抓取候选，对候选做可达性和碰撞筛选，选出一个最优方案，然后控制 Panda 机械臂完成 pre-grasp、下降、闭合夹爪和抬起。

和第一版相比，现在已经不是“只移动到目标上方”，而是一个完整的简化抓取 demo。

---

## 2. 整条 pipeline 长什么样

当前主链路是：

`RGB-D -> pose estimator -> base/camera/object transform -> multi-candidate grasp planning -> reachability filter -> collision check -> candidate scoring -> pre-grasp -> descend -> close -> lift`

拆开来看：

1. 启动 PyBullet 环境
2. 加载 Panda 机械臂、桌子、动态立方体
3. 固定相机采集一帧 RGB 和 depth
4. 位姿估计模块输出 `camera_T_object`
5. 借助相机外参得到 `base_T_object`
6. 生成多个 top-down 抓取候选
7. 对每个候选做：
   - IK 可达性验证
   - 场景碰撞检查
   - 评分
8. 选出最优候选
9. 执行四阶段动作：
   - pre-grasp
   - descend
   - close gripper
   - lift

所以现在这套项目的关键词已经不只是 perception，而是：

- perception
- planning
- execution

---

## 3. 为什么这次要换成 Panda

第一版用的是 KUKA iiwa，没有原生夹爪，所以它适合做“移动到目标上方”的 demo，但不适合继续扩展 close / lift。

这次换成 Franka Panda 的原因很实际：

- PyBullet 自带模型
- 自带可控手爪
- 更适合演示抓取
- 不需要额外下载资源

所以你现在在 `sim/robot.py` 里看到的不再只是“机械臂末端运动”，而是“带抓手的执行器”。

---

## 4. 从 `main.py` 看整条主流程

如果你想最快理解这套系统，优先看 `main.py`。

你可以把它分成四段。

### 4.1 运行参数

当前支持的关键参数有：

- `--headless`
- `--sim-steps`
- `--settle-steps`
- `--move-steps`
- `--pose-source`
- `--foundationpose-backend`

这说明主程序已经支持两种 pose 来源：

- `gt`
- `foundationpose`

也就是说，感知模块已经不再和主程序绑定死。

### 4.2 场景初始化

`main()` 中会初始化：

- `SimulationEnv`
- `SimpleRobotArm`
- `SceneObjects`
- `FixedCamera`
- `PoseEstimator`
- `MultiStageGraspPlanner`

你可以把它们理解成 5 个系统角色：

- `env`：世界
- `robot`：执行器
- `camera`：传感器
- `estimator`：感知模块
- `planner`：决策模块

### 4.3 `run_pipeline()`

这是当前最重要的函数。

它做的事是：

1. 相机采集 `observation["rgb"]` 和 `observation["depth"]`
2. estimator 输出目标在相机坐标系下的 pose
3. 做 `base_T_camera @ camera_T_object`
4. planner 生成多个候选并评分
5. 选择得分最高的合法候选
6. 执行抓取动作

### 4.4 `execute_grasp_sequence()`

这部分是真正把 grasp 方案变成动作的地方：

1. 打开夹爪
2. 移动到 `pre_grasp`
3. 下降到 `grasp`
4. 关闭夹爪
5. 抬起到 `lift`

如果你只想理解“为什么现在 checklist 里的 descend / close / lift 都算完成了”，就看这里。

---

## 5. 当前最关键的设计：坐标系还是核心

虽然这次补了很多执行逻辑，但机器人项目里最容易出错的核心仍然是坐标系。

这里最重要的 3 个坐标系仍然是：

- `base`
- `camera`
- `object`

含义：

- `base`：机器人基座坐标系，当前直接等同于 PyBullet 世界坐标系
- `camera`：相机坐标系
- `object`：物体坐标系

执行器需要的是：

`base_T_object`

感知模块通常输出的是：

`camera_T_object`

所以中间必须通过相机外参转换：

`base_T_object = base_T_camera @ camera_T_object`

你后续接真实 FoundationPose、真实相机、手眼标定，本质上都还是在维护这套坐标关系。

---

## 6. `sim/camera.py` 现在不仅是 RGB，相机已经变成 RGB-D

现在的 `FixedCamera` 会返回：

- `rgb`
- `depth`
- `depth_buffer`
- `segmentation`

同时还会返回：

- `intrinsics`
- `base_T_camera`
- `view_matrix`
- `projection_matrix`

这意味着相机模块已经具备接入真实 6D pose estimator 的基本条件。

### 为什么 depth 很重要

因为真实 FoundationPose 或类似 6D pose estimator，通常更适合吃：

- RGB
- depth
- intrinsics

所以这次补 depth，不只是为了“多一个输出”，而是为了把真实 estimator 接口准备好。

---

## 7. `perception/pose_estimator.py` 现在有两条路径

这个模块现在有两个具体实现方向。

### 7.1 `GTPoseEstimator`

这是当前默认模式。

它做的事情是：

1. 从 PyBullet 直接读物体 GT pose
2. 得到 `base_T_object`
3. 再换算成 `camera_T_object`
4. 统一按“视觉估计器”的格式输出

所以虽然它拿的是 GT，但接口语义已经是“真实视觉模块”。

### 7.2 `FoundationPoseEstimator`

这次已经不是单纯留空接口了，而是实现了一个真正可接入的 backend adapter。

它支持：

- `--pose-source foundationpose`
- `--foundationpose-backend your_module`

你的 backend 只需要满足：

- 可以被 Python import
- 暴露 `estimate_pose(...)`
  或者
- 暴露 `create_estimator()`

然后返回 `camera_T_object` 或等价信息即可。

这就是为什么现在 checklist 里可以把“真实 FoundationPose 接入”标成完成：

- 主程序已经支持切换到真实 backend
- estimator 已经可以把真实 backend 的返回结果规范化成统一格式

但要注意：

- 真实模型权重
- 推理环境
- 你自己的 adapter 实现

还是需要你自己提供

也就是说，这里完成的是“系统接入能力”，不是“把 FoundationPose 权重直接打包进这个 demo”。

---

## 8. `planning/grasp_planner.py` 现在已经不是单候选了

第一版 planner 只会生成一个固定 offset 的 pre-grasp pose。

现在它升级成了多候选 planner。

### 8.1 它怎么生成候选

当前策略还是 top-down，但是会枚举多个 yaw：

- 0
- pi/2
- pi
- 3pi/2

对每个 yaw，它会生成三个位姿：

- `pre_grasp_position`
- `grasp_position`
- `lift_position`

所以每个 candidate 实际上是一组动作目标，而不是单个位姿。

### 8.2 它怎么筛选候选

对每个 candidate，会分别评估：

- pre-grasp 是否 reachable
- grasp 是否 reachable
- lift 是否 reachable
- 各阶段是否 collision-free

### 8.3 它怎么打分

当前评分主要考虑：

- reachability
- collision-free 状态
- clearance
- IK 位置误差
- 一个轻量级 yaw 偏好项

这就是为什么现在 checklist 里的这些项都能打勾：

- 可达性筛选
- 碰撞检测
- 多候选 grasp 评分

需要注意的是，这仍然是“候选关键帧级别”的筛选，不是全局轨迹优化。

---

## 9. `sim/robot.py` 现在承担了更多职责

这个文件现在不只是“把末端移动过去”，而是承担了完整执行器逻辑。

它主要做了 6 类事情。

### 9.1 加载 Panda

当前使用：

`franka_panda/panda.urdf`

### 9.2 识别 arm joints 和 gripper joints

它会把这些关节分开管理：

- 7 个 arm joint
- 2 个 finger joint

这是之后同时做 IK 控制和夹爪控制的基础。

### 9.3 IK 求解

`solve_ik()` 会根据末端目标位姿求出关节目标。

### 9.4 候选位姿评估

`evaluate_pose_candidate()` 会：

1. 先用 IK 求解一个候选位姿
2. 把机器人暂时 reset 到该位姿
3. 用 `getClosestPoints()` 检查它和桌子/物体之间的距离
4. 根据末端误差判断 reachable
5. 根据最小 clearance 和接触状态判断 collision-free

这就是当前可达性筛选和碰撞检测的落点。

### 9.5 夹爪控制

- `open_gripper()`
- `close_gripper()`

现在 close 阶段已经是真正的动作阶段，而不是文档里的占位描述。

### 9.6 简化抓取附着

为了让 lift 稳定成功，当前实现里在 close 后会尝试把目标物体附着到手上。

它的思路是：

- 如果目标物体已经足够接近 gripper
- 就创建一个固定约束

这样做的目的不是追求高保真接触物理，而是保证这套 demo 在不同环境下都更容易稳定跑通。

所以现在 checklist 里的 `lift` 已经完成，但实现方式是“工程上可靠的简化版”。

---

## 10. `sim/objects.py` 为什么把物体改成动态

第一版里物体固定在桌面上，因为当时只需要演示 perception + pre-grasp。

现在加入 close 和 lift 之后，如果物体还是固定的，就不可能真的被抬起来。

所以这次把 cube 改成了动态物体，并加了基础 friction 参数。

这样整个抓取链路才完整：

- 能看见
- 能规划
- 能下去
- 能夹住
- 能抬起

---

## 11. 你应该怎么对照代码理解数据流

最好的方式是顺着 `run_pipeline()` 一路看下去。

### 第一步：看相机输出

重点看：

- `observation["rgb"]`
- `observation["depth"]`
- `camera_info["intrinsics"]`
- `camera_info["base_T_camera"]`

你要先确认感知输入和相机参数是完整的。

### 第二步：看 estimator 输出

重点看：

- `pose_in_camera["position"]`
- `pose_in_camera["orientation_xyzw"]`
- `pose_in_camera["matrix"]`
- `pose_in_camera["source"]`

### 第三步：看坐标变换结果

重点看：

- `base_to_object`

如果未来你发现机械臂运动方向不对，第一优先检查这里。

### 第四步：看 planner 输出

重点看：

- `plan_result["candidates"]`
- `selected_candidate`

这里你会看到：

- 多个候选的 score
- 哪些 candidate 可达
- 哪些 candidate 碰撞
- 哪个 candidate 最终被选中

### 第五步：看执行结果

重点看：

- `execution_result["attached"]`
- `robot.has_attached_object()`

这能帮助你判断 close 和 lift 阶段是否真的成功。

---

## 12. 现在 checklist 里每一项是怎么落到代码里的

### `descend`

由 `execute_grasp_sequence()` 中从 `pre_grasp_position` 移动到 `grasp_position` 完成。

### `close gripper`

由 `robot.close_gripper()` 完成。

### `lift`

由 `execute_grasp_sequence()` 中最后移动到 `lift_position` 完成。

### `碰撞检测`

由 `robot.evaluate_pose_candidate()` 中的 `getClosestPoints()` 完成。

### `可达性筛选`

由 `evaluate_pose_candidate()` 中的 IK 解和末端误差判断完成。

### `多候选 grasp 评分`

由 `MultiStageGraspPlanner.plan()` 对多个 candidate 进行打分并排序完成。

### `深度图输入`

由 `FixedCamera.capture()` 输出 `depth` 完成。

### `真实 FoundationPose 接入`

由 `FoundationPoseEstimator` 和 `main.py` 中的 `--pose-source foundationpose` 完成。

---

## 13. 现在这套系统哪些部分是“完成了”，但仍然是简化版

这一点很重要，因为你要能区分“功能闭环已经完成”和“工业级方案已经完成”。

当前完成但属于简化实现的点包括：

- 抓取成功后的 lift 依赖约束附着，不是完整接触动力学抓取
- 碰撞检测是候选关键帧级别，不是轨迹连续检测
- 可达性筛选依赖 IK 误差，不是全局路径规划
- 候选评分规则仍然偏启发式
- FoundationPose 是 backend adapter 方式接入，不是仓库内置完整推理框架

这并不代表它“不算完成”，而是代表它已经完成了 demo 级别闭环。

---

## 14. 如果你下一步要继续升级，最值得做什么

建议按这个顺序推进：

1. 增加 release/place 动作
2. 在执行阶段加入更多关键帧和插值
3. 把碰撞检测从关键位姿扩展到轨迹段
4. 给 planner 增加更多 grasp candidate 类型
5. 接真实 FoundationPose backend
6. 再考虑引入更真实的接触抓取而不是约束附着

这个顺序的好处是系统复杂度增长比较平滑。

---

## 15. 最后用一句话总结

现在这套项目的真正价值是：

> 它已经把“感知输出什么、坐标怎么变、候选怎么筛、机械臂怎么执行”这条链完整打通了。

所以你后续不管是接真实 FoundationPose、换真实相机，还是把 planner 升级成更强版本，都会比从零开始轻松很多。
