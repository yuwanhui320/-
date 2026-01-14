#  机器狗轨迹跟踪

# 1.基于角度误差和距离误差的比例控制（圆型轨迹）
## 1.1 代码介绍
  该部分为基于ROS的机器狗纯比例(P)控制，核心功能是：机器狗先移动到以(0,0)原点为圆心的指定半径圆周的「最近点」，停顿指定时间后，沿着该圆形轨迹持续绕圈运动；

**整体执行流程:**
  初始化等待动捕数据 → 阶段1：初始化计算 → 阶段2：直线趋近圆周最近点 → 阶段3：到位后原地停顿 → 阶段4：持续沿圆形轨迹绕圈

  其程序结构如下
  ```
  【程序启动】
    ↓
1. 执行 main() 函数：
    ├─ 初始化ROS节点：dog_circle_movement_p_control
    ├─ 创建 CircleMovementController 控制器对象
    │   └─ 执行类构造函数：初始化ROS订阅器(订阅动捕位姿话题) + 初始化ROS发布器(发布速度话题)
    └─ 调用 controller.run() → 进入【主控制循环】
    ↓
2. 【主控制循环】(ros::Rate 20Hz 固定频率，死循环：while(ros::ok()))
    ├─ 第一步：判断动捕数据是否就绪 (mocap_ready_ == true ?)
    │   ├─ ❌ 否 → 打印警告日志「等待动捕数据」→ rate.sleep() → ros::spinOnce() → 回到【主控制循环】顶部
    │   └─ ✅ 是 → 进入【核心：四阶段状态机分支判断】
    ↓
    ├─────────────────────────────────────────────────────────────────
    │                     ▶ 状态机：TaskStage 分支 ◀
    ├─────────────────────────────────────────────────────────────────
    │
    │ 【分支1：当前阶段 = STAGE_INIT 初始化阶段】
    │       ├─ 调用 calculateNearestPoint() 函数：
    │       │   ├─ 加互斥锁，读取机器人当前x/y坐标
    │       │   ├─ 计算机器人到原点的距离dist_to_center
    │       │   ├─ 求解【圆周最近点】target_x_、target_y_ (原点为圆心，固定半径)
    │       │   ├─ 用atan2(target_y_,target_x_)计算最近点极角θ₀
    │       │   ├─ 反推计算初始t值 circle_init_t_
    │       │   └─ 打印最近点坐标+初始t值日志
    │       └─ 修改状态：current_stage_ = STAGE_MOVE_TO_NEAREST → 回到主循环
    │
    │ 【分支2：当前阶段 = STAGE_MOVE_TO_NEAREST 移动到最近点】
    │       ├─ 调用 moveToTarget() 【核心P控制函数】→ 完整执行纯比例控制逻辑
    │       │   ├─ 加互斥锁，读取实时x/y/current_yaw
    │       │   ├─ 计算偏差：dx=目标x-当前x  dy=目标y-当前y
    │       │   ├─ 求解目标偏航角target_yaw = atan2(dy, dx)
    │       │   ├─ 距离偏差dist_error = hypot(dx, dy)
    │       │   ├─ 角度归一化：target_yaw→[0,2π]，航向偏差→[-π,π]
    │       │   ├─ 纯P计算速度：linear_x=P_LINEAR×距离偏差；angular_z=P_ANGULAR×角度偏差
    │       │   ├─ 速度限幅：线速度[-0.3,0.3]，角速度[-0.8,0.8]
    │       │   ├─ 发布geometry_msgs/Twist速度指令到/cmd_vel
    │       │   └─ 到位判断：dist_error < ARRIVE_THRESHOLD(0.05m) ?
    │       │       ├─ ✅ 是 → 发布【停止指令】(线速度/角速度=0)
    │       │       │   ├─ 记录停顿开始时间 pause_start_time_
    │       │       │   └─ 修改状态：current_stage_ = STAGE_PAUSE → 回到主循环
    │       │       └─ ❌ 否 → 无状态修改 → 回到主循环
    │
    │ 【分支3：当前阶段 = STAGE_PAUSE 原地停顿阶段】
    │       ├─ 计算已停顿时间 = 当前系统时间 - pause_start_time_
    │       ├─ 判断：已停顿时间 ≥ PAUSE_DURATION(2.0秒) ?
    │       │   ├─ ✅ 是 → 打印日志「停顿结束，开始绕圈」
    │       │   │   └─ 修改状态：current_stage_ = STAGE_CIRCLE_MOVE → 回到主循环
    │       │   └─ ❌ 否 → 保持停顿，不发布速度指令 → 回到主循环
    │
    │ 【分支4：当前阶段 = STAGE_CIRCLE_MOVE 持续绕圈阶段】
    │       ├─ 第一步：调用 generateCircleTarget() 生成实时圆周目标点
    │       │   ├─ 初始化静态变量：累计绕圈时间circle_elapsed_time
    │       │   ├─ 计算实时t值 = circle_init_t_ + circle_elapsed_time
    │       │   ├─ 计算实时极角 angle = (π / YAW_RATE_PARAM) × t
    │       │   ├─ 极坐标转直角坐标：target_x_=R×cos(angle)  target_y_=R×sin(angle)
    │       │   └─ 调试日志：打印t值、目标点、到原点距离
    │       ├─ 第二步：调用 moveToTarget() 【核心P控制函数】
    │       │   └─ 同分支2的完整P控制逻辑（跟踪实时生成的圆周目标点）
    │       └─ 无状态修改 → 持续生成目标点+跟踪 → 回到主循环
    │
    └─────────────────────────────────────────────────────────────────
    ↓
3. 循环收尾操作：
    ├─ rate.sleep()  → 保证主循环严格20Hz执行
    ├─ ros::spinOnce() → 处理所有ROS回调（核心：动捕数据的异步更新）
    └─ 回到【主控制循环】顶部，重复执行
    ↓
【程序终止】(ROS节点关闭：Ctrl+C / ros::ok()=false)
  ```
  >PID参数的选择与主循环频率有关，若机器狗速度过快可能因为轨迹更新速度过慢而无法准确找到下一个目标点，从而导致轨迹跟踪失败

  ## 1.2 实物操作
 **整体执行流程:**
  运行UDP.py程序（可选） → 阶段1：启动transformer程序，实现UDP和ROS的转换 → 阶段2：连接动捕系统 → 阶段3：启动circle.cpp程序
  ### 1.2.1 运行UDP
  UDP.py提供了一个可视化UI界面，便于对机器狗进行键盘控制。
> 该步骤并非必须，但如果启动了UDP，在后续跑程序时要切换到非手动模式
  <!-- 我不知道这个UDP程序的代码启动是什么，请后续同学添加 -->
  ### 1.2.2 启动transformer程序
  此步骤能使得UDP协议与ROS进行转换。在catkin_ws/src/Lite3_ROS/message_transformer文件夹下打开终端输入
  ```
  roslaunch message_transformer.launch
  ```
  ### 1.2.2 连接动捕系统
 **①确保动捕系统主机连接机器狗的WIFI**
- 名称：YCS-JYML-td9lsi  密码：12345678
- 
==否则会ping连接不通，请一定注意==

**②在动捕系统XINGYING APP中标定机器狗**
- C:\jk_for_novkov路径下查看是否已有dog.mars标定文件，已有可直接打开软件，点击开始即可
- 若需重新标定，到以上标定文件路径中将已有标定文件删去，打开软件，点击冻结帧，按住shift选中要标定的对象，右键点击create rig，命名即可
 
**③控制主机操作**
-  连接机器狗WIFI
-  测试 Ubuntu 是否跟 XINGYING 软件所在主机的网络连通，两台电脑的 IP 地址一定要在同一个网段（故均连接机器狗WIFI）。此处的IP为 XINGYING 软件所在主机的IP。若PING不通，请检查电脑的IP地址是否设置正确。
  ``` bash
  ping 192.168.2.65
  ```  
  -  ping通后，启动动捕系统的ros接口，此处的IP为 XINGYING 软件所在主机的IP。
  ``` bash
  roslaunch vrpn_client_ros sample.launch server:=192.168.2.65
  ```  
**④运行控制代码**
- 在VS Code中或终端中运行均可。遇到紧急情况Ctrl+C结束运行。

### 1.2.3 启动circle.cpp程序
在catkin_ws/src/Lite3_ROS/ros_dog_control下打开终端输入
```
rosrun ros_dog_control circle
```