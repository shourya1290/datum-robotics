export const TEST_LEG_URDF = `<?xml version="1.0"?>
<robot name="datum_test_rig">
  <material name="body_slate">
    <color rgba="0.78 0.75 0.70 1.0"/>
  </material>
  <material name="joint_orange">
    <color rgba="0.85 0.31 0.12 1.0"/>
  </material>

  <link name="base_link">
    <visual>
      <origin xyz="0 0 0.28" rpy="0 0 0"/>
      <geometry>
        <box size="0.24 0.16 0.06"/>
      </geometry>
      <material name="body_slate"/>
    </visual>
  </link>

  <joint name="coxa_joint" type="revolute">
    <parent link="base_link"/>
    <child link="coxa_link"/>
    <origin xyz="0.12 0 0.28" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-1.2" upper="1.2" effort="10" velocity="4.0"/>
  </joint>

  <link name="coxa_link">
    <visual>
      <origin xyz="0.06 0 0" rpy="0 1.5708 0"/>
      <geometry>
        <cylinder radius="0.025" length="0.12"/>
      </geometry>
      <material name="joint_orange"/>
    </visual>
  </link>

  <joint name="femur_joint" type="revolute">
    <parent link="coxa_link"/>
    <child link="femur_link"/>
    <origin xyz="0.12 0 0" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.4" upper="1.4" effort="10" velocity="4.0"/>
  </joint>

  <link name="femur_link">
    <visual>
      <origin xyz="0.09 0 0" rpy="0 1.5708 0"/>
      <geometry>
        <cylinder radius="0.02" length="0.18"/>
      </geometry>
      <material name="body_slate"/>
    </visual>
  </link>

  <joint name="tibia_joint" type="revolute">
    <parent link="femur_link"/>
    <child link="tibia_link"/>
    <origin xyz="0.18 0 0" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.2" upper="0.2" effort="10" velocity="4.0"/>
  </joint>

  <link name="tibia_link">
    <visual>
      <origin xyz="0 0 -0.11" rpy="0 0 0"/>
      <geometry>
        <cylinder radius="0.015" length="0.22"/>
      </geometry>
      <material name="body_slate"/>
    </visual>
  </link>
</robot>`;
