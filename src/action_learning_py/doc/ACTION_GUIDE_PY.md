# ROS2 Action 完全指南（Python 版）

> 从基础概念到机器人实战，系统掌握 ROS2 Action 通信机制（rclpy API）
>
> 通信机制概念与 C++ 版共用，请先阅读 `action_learning_cpp/doc/ACTION_GUIDE.md`；
> 本文档聚焦 **Python (rclpy) 的 API、线程模型与本包结构**。

---

## 目录

1. [包结构说明](#1-包结构说明)
2. [C++ 与 Python API 对照](#2-c-与-python-api-对照)
3. [Action Server（Python）](#3-action-serverpython)
4. [Action Client（Python）](#4-action-clientpython)
5. [线程模型与执行器](#5-线程模型与执行器)
6. [取消机制（Python）](#6-取消机制python)
7. [目标策略（Python）](#7-目标策略python)
8. [Action 与 LifecycleNode](#8-action-与-lifecyclenode)
9. [实战案例](#9-实战案例)
10. [CLI 工具](#10-cli-工具)
11. [最佳实践与常见问题](#11-最佳实践与常见问题)
12. [本包节点对照表](#12-本包节点对照表)

---

## 1. 包结构说明

```
action_learning_py
├── action/                     # Action 消息定义（与 C++ 版完全相同）
│   ├── CountUp.action
│   ├── Fibonacci.action
│   ├── MoveArm.action
│   └── Navigate.action
├── scripts/                    # Python 节点脚本（10 个）
├── launch/                     # 启动文件（8 个）
├── doc/
├── CMakeLists.txt
└── package.xml
```

**为什么用 ament_cmake 而不是 ament_python？**

自定义 Action 需要使用 rosidl 生成接口代码，而接口生成只支持 `ament_cmake`。
因此本包使用 `ament_cmake` 构建，`.action` 文件由 rosidl 同时生成 Python/C++ 接口，
Python 节点脚本通过 `install(PROGRAMS ...)` 安装，接口导入方式：

```python
from action_learning_py.action import Fibonacci

goal = Fibonacci.Goal()        # 目标消息
result = Fibonacci.Result()    # 结果消息
feedback = Fibonacci.Feedback()  # 反馈消息
```

CMakeLists.txt 中通过 `RENAME` 去掉 `.py` 后缀安装脚本，
使 `ros2 run` 命令与 C++ 版保持一致：

```cmake
foreach(script
    action_server_basic
    action_client_basic
    ...)
  install(PROGRAMS scripts/${script}.py
          DESTINATION lib/${PROJECT_NAME}
          RENAME ${script})
endforeach()
```

---

## 2. C++ 与 Python API 对照

| 概念 | C++ (rclcpp_action) | Python (rclpy.action) |
|------|--------------------|-----------------------|
| 创建 Server | `rclcpp_action::create_server<T>(node, name, handle_goal, handle_cancel, handle_accepted)` | `ActionServer(node, T, name, execute_callback=..., goal_callback=..., cancel_callback=...)` |
| 创建 Client | `rclcpp_action::create_client<T>(node, name)` | `ActionClient(node, T, name)` |
| 等待服务端 | `client->wait_for_action_server(10s)` | `client.wait_for_server(timeout_sec=10.0)` |
| 目标请求回调 | `handle_goal(uuid, goal)` 返回 `GoalResponse` | `goal_callback(goal)` 直接收目标消息，返回 `GoalResponse.ACCEPT/REJECT` |
| 取消请求回调 | `handle_cancel(goal_handle)` 返回 `CancelResponse` | `cancel_callback(goal_handle)` 返回 `CancelResponse.ACCEPT/REJECT` |
| 目标接受回调 | `handle_accepted(goal_handle)` 中开线程 | `handle_accepted_callback(goal_handle)`，默认实现调用 `goal_handle.execute()`（调度执行任务，不阻塞） |
| 执行回调 | `execute(goal_handle)`，结果通过 `succeed(result)` 传入 | `execute_callback(goal_handle)`，**返回值就是 Result**，`succeed()/abort()/canceled()` 不带参数 |
| 获取目标内容 | `goal_handle->get_goal()` | `goal_handle.request` |
| 检查取消 | `goal_handle->is_canceling()` | `goal_handle.is_cancel_requested`（属性） |
| 检查活动状态 | `goal_handle->is_active()` | `goal_handle.is_active`（属性） |
| 发布反馈 | `goal_handle->publish_feedback(feedback)` | `goal_handle.publish_feedback(feedback)` |
| 发送目标 | `client->async_send_goal(goal, options)` 三个回调打包在 `SendGoalOptions` | `send_goal_async(goal, feedback_callback)` 返回 Future，用 `add_done_callback` 链式注册回调 |
| 目标是否被接受 | `goal_response_callback` 中判空指针 | `goal_handle.accepted`（属性） |
| 获取结果 | `async_get_result()` / `result_callback` 中 `result.code` | `goal_handle.get_result_async()`，响应中 `status == GoalStatus.STATUS_SUCCEEDED` |
| 取消目标 | `client->async_cancel_goal(handle)` | `goal_handle.cancel_goal_async()`（ClientGoalHandle 的方法） |
| 结果码 | `rclcpp_action::ResultCode::SUCCEEDED` 等 | `action_msgs.msg.GoalStatus.STATUS_SUCCEEDED` 等 |

---

## 3. Action Server（Python）

```python
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from action_learning_py.action import CountUp

class Server(Node):
    def __init__(self):
        super().__init__('server')
        self.action_server = ActionServer(
            self,
            CountUp,
            'count_up',
            execute_callback=self.execute_callback,      # 执行逻辑
            goal_callback=self.goal_callback,            # 接受/拒绝（默认全接受）
            handle_accepted_callback=self.handle_accepted_callback,  # 默认：调度执行
            cancel_callback=self.cancel_callback)        # 默认全拒绝取消

    def goal_callback(self, goal_request):
        if goal_request.target <= 0:
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        feedback = CountUp.Feedback()
        result = CountUp.Result()

        for i in range(goal_handle.request.target):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()       # 标记取消状态
                return result                # 返回值作为取消结果发给客户端
            feedback.current_count = i
            goal_handle.publish_feedback(feedback)
            time.sleep(1.0)

        goal_handle.succeed()
        return result                        # 返回值作为最终结果发给客户端
```

三种终止方式（返回前调用其一，每个 GoalHandle 只能调用一次）：

| 方法 | 含义 | 客户端收到的 status |
|------|------|---------------------|
| `succeed()` | 执行成功 | `GoalStatus.STATUS_SUCCEEDED` |
| `abort()` | 执行失败/异常终止 | `GoalStatus.STATUS_ABORTED` |
| `canceled()` | 被取消 | `GoalStatus.STATUS_CANCELED` |

> 若 execute_callback 正常返回但没调用终止方法，rclpy 会自动按 `abort()` 处理。

---

## 4. Action Client（Python）

Python 版通过 **Future 链** 组织回调（对应 C++ 的 `SendGoalOptions`）：

```python
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from action_learning_py.action import CountUp

class Client(Node):
    def __init__(self):
        super().__init__('client')
        self.client = ActionClient(self, CountUp, 'count_up')
        self.client.wait_for_server(timeout_sec=10.0)

        goal_msg = CountUp.Goal()
        goal_msg.target = 5

        # 1. 异步发送目标（feedback_callback 注册反馈回调）
        send_goal_future = self.client.send_goal_async(
            goal_msg, feedback_callback=self.feedback_callback)
        # 2. 注册目标响应回调
        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected')
            return
        # 3. 注册结果回调
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.result_callback)

    def feedback_callback(self, feedback_msg):
        # 注意：入参是 FeedbackMessage（含 goal_id 与 feedback 两个字段）
        fb = feedback_msg.feedback
        self.get_logger().info(f'current={fb.current_count}')

    def result_callback(self, future):
        response = future.result()   # 含 status 与 result 两个字段
        if response.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f'final={response.result.final_count}')
```

取消目标：

```python
# 保存 goal_handle 后，在需要时取消（回调/定时器中）
goal_handle.cancel_goal_async()
```

---

## 5. 线程模型与执行器

这是 C++ 与 Python 差异最大的部分：

| 行为 | C++ (rclcpp) | Python (rclpy) |
|------|-------------|----------------|
| execute 运行位置 | `handle_accepted` 中手动 `std::thread` | executor 调度的任务（`goal_handle.execute()` 只是调度，不阻塞） |
| 执行期间处理其他事件 | 天然并发（独立线程） | 需要 `MultiThreadedExecutor`，否则单线程 executor 被执行回调占满，取消请求不会被处理 |
| 定时休眠 | `rclcpp::Rate(1)`（时钟休眠） | 直接 `time.sleep()`。**不要在 execute 回调中用 `node.create_rate()`**：Rate 依赖 executor 触发定时器回调，单线程 executor 下会与执行回调互相等待而死锁 |

实践规则：

1. **服务端节点用 `MultiThreadedExecutor`**（只要它需要执行期间处理取消/新目标）：

   ```python
   executor = MultiThreadedExecutor(num_threads=4)
   executor.add_node(node)
   executor.spin()
   ```

2. **execute 回调中用 `time.sleep()` 控制节奏**；
3. 纯客户端节点用 `rclpy.spin(node)` 即可；
4. 不要在回调里同步阻塞等待 Future（如 `future.result()`）——那是给**独立线程**用的。

---

## 6. 取消机制（Python）

```
Client                                Server
  |                                     |
  |── goal_handle.cancel_goal_async() →| cancel_callback 返回 ACCEPT
  |                                     | is_cancel_requested == True
  |                                     | 清理资源...
  |<─── Result (STATUS_CANCELED) ──────| goal_handle.canceled() + return result
```

服务端优雅取消（execute 回调内）：

```python
if goal_handle.is_cancel_requested:
    result.final_count = i            # 保存中间结果
    time.sleep(0.2)                   # 模拟清理资源
    goal_handle.canceled()
    return result
```

客户端定时取消（05_action_cancel_demo.py）：

```python
# 提前创建定时器并暂停，避免在回调中创建实体
self.cancel_timer = self.create_timer(3.0, self.cancel_timer_callback)
self.cancel_timer.cancel()

def goal_response_callback(self, future):
    goal_handle = future.result()
    if goal_handle.accepted:
        self.current_goal_handle = goal_handle
        self.cancel_timer.reset()     # 3 秒后触发取消

def cancel_timer_callback(self):
    self.current_goal_handle.cancel_goal_async()
    self.cancel_timer.cancel()        # 只触发一次
```

---

## 7. 目标策略（Python）

与 C++ 版思路一致（06_action_server_policy.py）：

- **REJECT**：`goal_callback` 中检查 `current_goal_handle.is_active`，忙碌则 `GoalResponse.REJECT`；
- **PREEMPT**：`handle_accepted_callback` 中替换 `current_goal_handle`，
  旧目标的 execute 回调检测到 `self.current_goal_handle is not goal_handle` 后自行 `abort()`；
- 通过参数 `policy:=preempt|reject` 配置。

⚠️ 不要在 `goal_callback` 中直接终止旧目标：`goal_callback` 只是决定接受与否，
终止动作必须由旧目标自己的 execute 回调完成。

⚠️ rclpy 状态机限制：`EXECUTING` 状态下只能合法迁移到 `ABORTED`/`SUCCEEDED`
或先经 `CANCELING`（客户端请求取消）再到 `CANCELED`。被抢占的目标直接调用
`canceled()` 会抛 RCLError，应使用 `abort()`（客户端收到 `STATUS_ABORTED`）。

---

## 8. Action 与 LifecycleNode

rclpy 中 `LifecycleNode` 继承自 `Node`，可直接作为 ActionServer 的节点参数：

```python
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn
from rclpy.action import ActionServer

class LifecycleActionServer(LifecycleNode):
    def __init__(self):
        super().__init__('lifecycle_action_server')
        self.action_server = None
        self.accepting_goals = False

    def on_configure(self, state):
        self.action_server = ActionServer(
            self, CountUp, 'count_up',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback)
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state):
        self.accepting_goals = True      # 开始接受目标
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state):
        self.accepting_goals = False     # 停止接受新目标（执行中的会被 abort）
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, state):
        self.action_server.destroy()     # 销毁 Action Server
        self.action_server = None
        return TransitionCallbackReturn.SUCCESS
```

状态对应关系（与 C++ 版相同）：

| 生命周期状态 | Action 行为 |
|-------------|------------|
| Unconfigured | 服务不存在（Server 未创建） |
| Inactive | 服务存在但拒绝所有新目标 |
| Active | 正常接受和执行 |
| Finalized | 服务已销毁 |

生命周期控制：

```bash
ros2 lifecycle set /lifecycle_action_server configure
ros2 lifecycle set /lifecycle_action_server activate
ros2 lifecycle set /lifecycle_action_server deactivate
```

---

## 9. 实战案例

### 案例一：机械臂控制（08_robot_arm_demo.py）

- `JointSimulator` 模拟关节：`step_toward(target, speed, dt)` 平滑插值；
- 20Hz 控制频率（`time.sleep(0.05)`），速度因子 0.1x~2.0x；
- 目标验证：角度 `[-pi, pi]`、速度 `[0.1, 2.0]`；
- 取消时保存当前角度，关节状态跨目标保持；
- 客户端按"旋转→下降→回原点"序列连发三个目标（结果回调中触发下一个）；
- 提供 `run_client` 参数，协调器演示时关闭内置客户端。

### 案例二：机器人导航（09_robot_nav_demo.py）

- `Point2D.move_toward()` 沿直线逼近目标，20Hz 反馈；
- 反馈包含当前位置、剩余距离、进度百分比、状态；
- 2% 概率模拟障碍物（固定随机种子 42，便于复现），暂停 0.5s 避障；
- 客户端按 4 个路径点巡逻（3,0) → (3,4) → (0,4) → (0,0)。

### 案例三：多 Action 协调（10_task_coordinator.py）

- 同时持有 `move_arm` 与 `navigate` 两个客户端；
- 流水线运行在**独立线程**（`threading.Thread`），executor 不被阻塞；
- 用 `concurrent.futures.Future` 把异步结果桥接给流水线线程：
  目标响应回调中调用 `get_result_async()`，结果回调中 `pipeline_future.set_result(response)`；
- 流水线线程 `future.result(timeout=30)` 汇聚并行阶段结果；
- 三阶段编排：并行启动 → 顺序抓取 → 并行返回，任一失败终止流水线。

---

## 10. CLI 工具

```bash
# 列出所有 Action
ros2 action list

# 查看 Action 类型 / 信息
ros2 action type /count_up
ros2 action info /count_up

# 发送目标（CLI 方式）
ros2 action send_goal /count_up action_learning_py/action/CountUp "{target: 5}"

# 发送目标并显示反馈
ros2 action send_goal /fibonacci action_learning_py/action/Fibonacci "{order: 10}" --feedback

# 查看消息定义
ros2 interface show action_learning_py/action/CountUp

# 监控底层通道（Action 构建在 Topic/Service 之上）
ros2 topic list --include-hidden-topics
ros2 service list --include-hidden-services
```

---

## 11. 最佳实践与常见问题

#### 1. 执行期间取消无效？

服务端用了 `rclpy.spin()`（单线程 executor）：execute 回调占满唯一线程，
取消请求永远轮不到处理。改用 `MultiThreadedExecutor`。

#### 2. execute 回调中能用 `node.create_rate()` 吗？

不能（单线程下会死锁）。Rate 的 sleep 依赖 executor 触发内部定时器，
而 execute 回调本身正在占用 executor。直接用 `time.sleep()`。

#### 3. 每一步都检查取消

```python
for i in range(target):
    if goal_handle.is_cancel_requested:
        goal_handle.canceled()
        return result
    do_work()
```

#### 4. 反馈要轻量且自包含

每条反馈应包含完整信息（当前值、进度百分比），不依赖前一条累加。

#### 5. 目标验证放在 goal_callback 中

提前验证（范围、速度、忙碌检查），避免无效执行。

#### 6. 如何调试 Action 通信？

```bash
ros2 action info /move_arm
ros2 topic echo /move_arm/_action/feedback
ros2 topic echo /move_arm/_action/status
```

#### 7. 为什么同一个进程里 Server + Client 要用 MultiThreadedExecutor？

客户端的回调（目标响应/反馈/结果）与服务端的执行任务共享 executor 线程池，
单线程会互相阻塞，导致假死。

---

## 12. 本包节点对照表

| 编号 | 节点 | 类型 | 知识点 |
|------|------|------|--------|
| 01 | action_server_basic | Server | 基础创建、goal/cancel/execute 回调 |
| 02 | action_client_basic | Client | 基础发送、Future 链式回调、GoalStatus |
| 03 | 03_action_server_feedback | Server | 10Hz反馈、互斥执行、优雅取消 |
| 04 | 04_action_client_feedback | Client | 进度条、ETA估算、参数化目标、话题触发 |
| 05 | 05_action_cancel_demo | Server+Client | 取消流程、资源清理、定时取消 |
| 06 | 06_action_server_policy | Server | REJECT/PREEMPT策略、目标验证 |
| 07 | 07_action_lifecycle_server | Lifecycle | 按状态启停Action、lifecycle+action |
| 08 | 08_robot_arm_demo | Server+Client | MoveArm实战、关节模拟、速度控制 |
| 09 | 09_robot_nav_demo | Server+Client | Navigate实战、路径点、障碍检测 |
| 10 | 10_task_coordinator | Client | 多Action协调、并行+顺序、Future桥接 |

### Launch 文件对照表

| 编号 | Launch | 节点组合 |
|------|--------|----------|
| 01 | 01_action_basic | action_server_basic + action_client_basic |
| 02 | 02_action_feedback | 03_action_server_feedback + 04_action_client_feedback |
| 03 | 03_action_cancel | 05_action_cancel_demo (自包含) |
| 04 | 04_action_goal_policy | 06_action_server_policy + 04_action_client_feedback |
| 05 | 05_action_lifecycle | 07_action_lifecycle_server + 04_action_client_feedback |
| 06 | 06_robot_arm | 08_robot_arm_demo (自包含) |
| 07 | 07_robot_nav | 09_robot_nav_demo (自包含) |
| 08 | 08_task_coordinator | 08/09 (run_client:=false) + 10_task_coordinator |
