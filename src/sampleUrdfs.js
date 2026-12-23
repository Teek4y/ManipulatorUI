/**
 * 内置示例 URDF 定义模块
 *
 * 提供两个预定义的机械臂 URDF（Unified Robot Description Format）XML 字符串，
 * 用于在没有外部 URDF 文件时提供默认的机器人模型：
 * - "5"：5 自由度机械臂（5 个旋转关节 + 末端夹爪）
 * - "7"：7 自由度机械臂（7 个旋转关节 + 末端夹爪）
 *
 * URDF 结构说明：
 * - <link>：刚体连杆，定义运动链中的刚性部件
 * - <joint type="revolute">：旋转关节，连接父子连杆
 *   - <parent>/<child>：指定父子连杆名称
 *   - <origin xyz="..." rpy="...">：关节相对于父连杆的偏移（平移+RPY旋转）
 *   - <axis xyz="...">：关节旋转轴方向
 *   - <limit lower="..." upper="..." effort="..." velocity="...">：关节限位
 */

// 导出内置示例 URDF 对象，键为自由度数量，值为 URDF XML 字符串
export const SAMPLE_URDFS = {

  // ── 5 自由度机械臂 ──────────────────────────────────────────────
  // 结构：base_link → link_1 → link_2 → link_3 → link_4 → gripper_link
  // 关节：joint_1(基座旋转Z) → joint_2(肩部旋转Y) → joint_3(肘部旋转Y)
  //       → joint_4(腕部旋转X) → joint_5(夹爪旋转Z)
  "5": `<?xml version="1.0"?>
<robot name="sample_5_function_arm">
  <!-- 基座连杆：固定底座 -->
  <link name="base_link" />
  <!-- 第 1 连杆：基座旋转部分 -->
  <link name="link_1" />
  <!-- 第 2 连杆：肩部连杆 -->
  <link name="link_2" />
  <!-- 第 3 连杆：肘部连杆 -->
  <link name="link_3" />
  <!-- 第 4 连杆：腕部连杆 -->
  <link name="link_4" />
  <!-- 末端夹爪连杆 -->
  <link name="gripper_link" />

  <!-- 关节 1：基座旋转关节，绕 Z 轴旋转 -->
  <joint name="joint_1" type="revolute">
    <!-- 父连杆：基座 -->
    <parent link="base_link" />
    <!-- 子连杆：第 1 连杆 -->
    <child link="link_1" />
    <!-- 关节原点：相对基座沿 Z 轴偏移 0.12m（基座高度） -->
    <origin xyz="0 0 0.12" rpy="0 0 0" />
    <!-- 旋转轴：Z 轴（垂直向上），实现基座水平旋转 -->
    <axis xyz="0 0 1" />
    <!-- 关节限位：±180°(±3.14rad)，最大力矩 80N·m，最大角速度 1.5rad/s -->
    <limit lower="-3.14" upper="3.14" effort="80" velocity="1.5" />
  </joint>

  <!-- 关节 2：肩部旋转关节，绕 Y 轴旋转 -->
  <joint name="joint_2" type="revolute">
    <!-- 父连杆：第 1 连杆 -->
    <parent link="link_1" />
    <!-- 子连杆：第 2 连杆（肩部） -->
    <child link="link_2" />
    <!-- 关节原点：相对第 1 连杆沿 X 偏移 0.12m、Z 偏移 0.22m（肩部偏移） -->
    <origin xyz="0.12 0 0.22" rpy="0 0 0" />
    <!-- 旋转轴：Y 轴（横向），实现肩部俯仰 -->
    <axis xyz="0 1 0" />
    <!-- 关节限位：±126°(±2.2rad)，最大力矩 80N·m，最大角速度 1.2rad/s -->
    <limit lower="-2.2" upper="2.2" effort="80" velocity="1.2" />
  </joint>

  <!-- 关节 3：肘部旋转关节，绕 Y 轴旋转 -->
  <joint name="joint_3" type="revolute">
    <!-- 父连杆：第 2 连杆（肩部） -->
    <parent link="link_2" />
    <!-- 子连杆：第 3 连杆（肘部） -->
    <child link="link_3" />
    <!-- 关节原点：相对肩部沿 X 偏移 0.32m（大臂长度） -->
    <origin xyz="0.32 0 0" rpy="0 0 0" />
    <!-- 旋转轴：Y 轴（横向），实现肘部俯仰 -->
    <axis xyz="0 1 0" />
    <!-- 关节限位：±132°(±2.3rad)，最大力矩 80N·m，最大角速度 1.2rad/s -->
    <limit lower="-2.3" upper="2.3" effort="80" velocity="1.2" />
  </joint>

  <!-- 关节 4：腕部旋转关节，绕 X 轴旋转 -->
  <joint name="joint_4" type="revolute">
    <!-- 父连杆：第 3 连杆（肘部） -->
    <parent link="link_3" />
    <!-- 子连杆：第 4 连杆（腕部） -->
    <child link="link_4" />
    <!-- 关节原点：相对肘部沿 X 偏移 0.26m（小臂长度） -->
    <origin xyz="0.26 0 0" rpy="0 0 0" />
    <!-- 旋转轴：X 轴（轴向），实现腕部滚转 -->
    <axis xyz="1 0 0" />
    <!-- 关节限位：±180°(±3.14rad)，最大力矩 45N·m，最大角速度 1.4rad/s -->
    <limit lower="-3.14" upper="3.14" effort="45" velocity="1.4" />
  </joint>

  <!-- 关节 5：夹爪旋转关节，绕 Z 轴旋转 -->
  <joint name="joint_5" type="revolute">
    <!-- 父连杆：第 4 连杆（腕部） -->
    <parent link="link_4" />
    <!-- 子连杆：夹爪 -->
    <child link="gripper_link" />
    <!-- 关节原点：相对腕部沿 X 偏移 0.18m（腕部到夹爪距离） -->
    <origin xyz="0.18 0 0" rpy="0 0 0" />
    <!-- 旋转轴：Z 轴（垂直），实现夹爪水平旋转 -->
    <axis xyz="0 0 1" />
    <!-- 关节限位：±46°(±0.8rad)，最大力矩 30N·m，最大角速度 1.0rad/s -->
    <limit lower="-0.8" upper="0.8" effort="30" velocity="1.0" />
  </joint>
</robot>`,

  // ── 7 自由度机械臂 ──────────────────────────────────────────────
  // 结构：base_link → link_1 → link_2 → link_3 → link_4 → link_5 → link_6 → gripper_link
  // 关节：joint_1(基座旋转Z) → joint_2(肩部旋转Y) → joint_3(肘部旋转Y)
  //       → joint_4(腕部旋转X) → joint_5(腕部俯仰Y) → joint_6(腕部滚转X)
  //       → joint_7(夹爪旋转Z)
  "7": `<?xml version="1.0"?>
<robot name="sample_7_function_arm">
  <!-- 基座连杆：固定底座 -->
  <link name="base_link" />
  <!-- 第 1 连杆：基座旋转部分 -->
  <link name="link_1" />
  <!-- 第 2 连杆：肩部连杆 -->
  <link name="link_2" />
  <!-- 第 3 连杆：肘部连杆 -->
  <link name="link_3" />
  <!-- 第 4 连杆：腕部连杆 1 -->
  <link name="link_4" />
  <!-- 第 5 连杆：腕部连杆 2 -->
  <link name="link_5" />
  <!-- 第 6 连杆：腕部连杆 3 -->
  <link name="link_6" />
  <!-- 末端夹爪连杆 -->
  <link name="gripper_link" />

  <!-- 关节 1：基座旋转关节，绕 Z 轴旋转 -->
  <joint name="joint_1" type="revolute">
    <!-- 父连杆：基座 -->
    <parent link="base_link" />
    <!-- 子连杆：第 1 连杆 -->
    <child link="link_1" />
    <!-- 关节原点：相对基座沿 Z 轴偏移 0.14m（基座高度） -->
    <origin xyz="0 0 0.14" rpy="0 0 0" />
    <!-- 旋转轴：Z 轴（垂直向上），实现基座水平旋转 -->
    <axis xyz="0 0 1" />
    <!-- 关节限位：±180°(±3.14rad)，最大力矩 80N·m，最大角速度 1.5rad/s -->
    <limit lower="-3.14" upper="3.14" effort="80" velocity="1.5" />
  </joint>

  <!-- 关节 2：肩部旋转关节，绕 Y 轴旋转 -->
  <joint name="joint_2" type="revolute">
    <!-- 父连杆：第 1 连杆 -->
    <parent link="link_1" />
    <!-- 子连杆：第 2 连杆（肩部） -->
    <child link="link_2" />
    <!-- 关节原点：相对第 1 连杆沿 X 偏移 0.08m、Z 偏移 0.20m（肩部偏移） -->
    <origin xyz="0.08 0 0.20" rpy="0 0 0" />
    <!-- 旋转轴：Y 轴（横向），实现肩部俯仰 -->
    <axis xyz="0 1 0" />
    <!-- 关节限位：±137°(±2.4rad)，最大力矩 80N·m，最大角速度 1.3rad/s -->
    <limit lower="-2.4" upper="2.4" effort="80" velocity="1.3" />
  </joint>

  <!-- 关节 3：肘部旋转关节，绕 Y 轴旋转 -->
  <joint name="joint_3" type="revolute">
    <!-- 父连杆：第 2 连杆（肩部） -->
    <parent link="link_2" />
    <!-- 子连杆：第 3 连杆（肘部） -->
    <child link="link_3" />
    <!-- 关节原点：相对肩部沿 X 偏移 0.28m（大臂长度） -->
    <origin xyz="0.28 0 0" rpy="0 0 0" />
    <!-- 旋转轴：Y 轴（横向），实现肘部俯仰 -->
    <axis xyz="0 1 0" />
    <!-- 关节限位：±143°(±2.5rad)，最大力矩 80N·m，最大角速度 1.3rad/s -->
    <limit lower="-2.5" upper="2.5" effort="80" velocity="1.3" />
  </joint>

  <!-- 关节 4：腕部旋转关节 1，绕 X 轴旋转 -->
  <joint name="joint_4" type="revolute">
    <!-- 父连杆：第 3 连杆（肘部） -->
    <parent link="link_3" />
    <!-- 子连杆：第 4 连杆（腕部 1） -->
    <child link="link_4" />
    <!-- 关节原点：相对肘部沿 X 偏移 0.24m（小臂长度） -->
    <origin xyz="0.24 0 0" rpy="0 0 0" />
    <!-- 旋转轴：X 轴（轴向），实现腕部滚转 -->
    <axis xyz="1 0 0" />
    <!-- 关节限位：±180°(±3.14rad)，最大力矩 55N·m，最大角速度 1.4rad/s -->
    <limit lower="-3.14" upper="3.14" effort="55" velocity="1.4" />
  </joint>

  <!-- 关节 5：腕部旋转关节 2，绕 Y 轴旋转 -->
  <joint name="joint_5" type="revolute">
    <!-- 父连杆：第 4 连杆（腕部 1） -->
    <parent link="link_4" />
    <!-- 子连杆：第 5 连杆（腕部 2） -->
    <child link="link_5" />
    <!-- 关节原点：相对腕部 1 沿 X 偏移 0.16m（腕部连杆长度） -->
    <origin xyz="0.16 0 0" rpy="0 0 0" />
    <!-- 旋转轴：Y 轴（横向），实现腕部俯仰 -->
    <axis xyz="0 1 0" />
    <!-- 关节限位：±160°(±2.8rad)，最大力矩 45N·m，最大角速度 1.4rad/s -->
    <limit lower="-2.8" upper="2.8" effort="45" velocity="1.4" />
  </joint>

  <!-- 关节 6：腕部旋转关节 3，绕 X 轴旋转 -->
  <joint name="joint_6" type="revolute">
    <!-- 父连杆：第 5 连杆（腕部 2） -->
    <parent link="link_5" />
    <!-- 子连杆：第 6 连杆（腕部 3） -->
    <child link="link_6" />
    <!-- 关节原点：相对腕部 2 沿 X 偏移 0.14m（腕部连杆长度） -->
    <origin xyz="0.14 0 0" rpy="0 0 0" />
    <!-- 旋转轴：X 轴（轴向），实现腕部滚转 -->
    <axis xyz="1 0 0" />
    <!-- 关节限位：±180°(±3.14rad)，最大力矩 35N·m，最大角速度 1.5rad/s -->
    <limit lower="-3.14" upper="3.14" effort="35" velocity="1.5" />
  </joint>

  <!-- 关节 7：夹爪旋转关节，绕 Z 轴旋转 -->
  <joint name="joint_7" type="revolute">
    <!-- 父连杆：第 6 连杆（腕部 3） -->
    <parent link="link_6" />
    <!-- 子连杆：夹爪 -->
    <child link="gripper_link" />
    <!-- 关节原点：相对腕部 3 沿 X 偏移 0.12m（腕部到夹爪距离） -->
    <origin xyz="0.12 0 0" rpy="0 0 0" />
    <!-- 旋转轴：Z 轴（垂直），实现夹爪水平旋转 -->
    <axis xyz="0 0 1" />
    <!-- 关节限位：±46°(±0.8rad)，最大力矩 25N·m，最大角速度 1.0rad/s -->
    <limit lower="-0.8" upper="0.8" effort="25" velocity="1.0" />
  </joint>
</robot>`
};