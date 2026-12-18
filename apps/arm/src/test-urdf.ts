export const TEST_ARM_URDF = `<?xml version="1.0"?>
<robot name="datum_arm_test_rig">
  <material name="arm_slate">
    <color rgba="0.78 0.75 0.70 1.0"/>
  </material>
  <material name="arm_orange">
    <color rgba="0.85 0.31 0.12 1.0"/>
  </material>

  <link name="base_link">
    <visual>
      <origin xyz="0 0 0.04" rpy="0 0 0"/>
      <geometry>
        <cylinder radius="0.09" length="0.08"/>
      </geometry>
      <material name="arm_slate"/>
    </visual>
  </link>

  <joint name="base_yaw" type="revolute">
    <parent link="base_link"/>
    <child link="shoulder_link"/>
    <origin xyz="0 0 0.08" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-2.8" upper="2.8" effort="15" velocity="3.0"/>
  </joint>

  <link name="shoulder_link">
    <visual>
      <origin xyz="0 0 0.06" rpy="0 0 0"/>
      <geometry>
        <box size="0.07 0.07 0.12"/>
      </geometry>
      <material name="arm_orange"/>
    </visual>
  </link>

  <joint name="shoulder_pitch" type="revolute">
    <parent link="shoulder_link"/>
    <child link="upper_arm"/>
    <origin xyz="0 0 0.12" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.6" upper="1.6" effort="15" velocity="3.0"/>
  </joint>

  <link name="upper_arm">
    <visual>
      <origin xyz="0 0 0.14" rpy="0 0 0"/>
      <geometry>
        <cylinder radius="0.025" length="0.28"/>
      </geometry>
      <material name="arm_slate"/>
    </visual>
  </link>

  <joint name="elbow_pitch" type="revolute">
    <parent link="upper_arm"/>
    <child link="forearm"/>
    <origin xyz="0 0 0.28" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.2" upper="2.2" effort="12" velocity="3.5"/>
  </joint>

  <link name="forearm">
    <visual>
      <origin xyz="0 0 0.11" rpy="0 0 0"/>
      <geometry>
        <cylinder radius="0.02" length="0.22"/>
      </geometry>
      <material name="arm_slate"/>
    </visual>
  </link>
</robot>`;
