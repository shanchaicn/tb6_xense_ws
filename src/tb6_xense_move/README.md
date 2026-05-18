# tb6_xense_move

TB6 机械臂运动桥接：提供 FollowJointTrajectory action 与**记录/还原关节角**服务。

## 记录角度与还原角度

在 **trajectory_bridge_node**（真机 RPC 控制）中提供两个服务，无需额外接口包：

| 服务名 | 类型 | 说明 |
|--------|------|------|
| `record_joint_positions` | std_srvs/Trigger | 记录当前 6 关节角（来自 /joint_states），保存到节点内部 |
| `restore_joint_positions` | std_srvs/Trigger | 运动到最近一次记录的角度 |

**使用前**：需有 `/joint_states` 来源（如 `tb6_xense_robot_state_broadcaster` 或 joint_state_publisher_gui），且 trajectory_bridge 已连上真机 RPC。

**命令行示例：**

```bash
# 把机械臂挪到目标姿态后，记录当前角度
ros2 service call /record_joint_positions std_srvs/srv/Trigger {}

# 之后任意时刻还原到该姿态
ros2 service call /restore_joint_positions std_srvs/srv/Trigger {}
```

**在代码中调用：**

```python
from std_srvs.srv import Trigger
# record
cli = node.create_client(Trigger, 'record_joint_positions')
cli.call_async(Trigger.Request())
# restore
cli2 = node.create_client(Trigger, 'restore_joint_positions')
cli2.call_async(Trigger.Request())
```

注意：只保存**最近一次**记录；多次调用 `record` 会覆盖。
