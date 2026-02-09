
import math

def create_urdf():
    # Robot Parameters
    body_width = 0.3    # Square body side length
    body_height = 0.1   # Body height (thickness)
    mass_body = 5.0     # Body mass
    
    wheel_radius = 0.05
    wheel_width = 0.02
    wheel_mass = 0.5
    
    # Distance from center to wheel center
    # User requested: "distance from the center of the body to the wheel is the same"
    # and "wheel are angle at a 45 degree".
    # Let's say the wheels are placed at the corners of a square, but rotated.
    # To place them on a circle, let R be the distance from center.
    # If body is square 0.3x0.3, corners are at +/- 0.15, +/- 0.15.
    # Distance to corner is sqrt(0.15^2 + 0.15^2) approx 0.212
    # Let's use R = 0.2
    
    R = 0.2
    
    # Angles for the 4 wheels: 45, 135, 225, 315 degrees (pi/4, 3pi/4, 5pi/4, 7pi/4)
    # The user says "wheels are angled at a 45 degree".
    # Usually for omni-wheels/mecanum, the roller angle is 45, but here the wheel ITSELF is angled?
    # "wheel [axis] are angle at a 45 degree like the current craete_robot_urdf"
    # In previous code (which I saw), there was yaw rotation.
    
    # Let's assume the wheel's rotation axis is in the XY plane, angled 45 degrees relative to body X/Y.
    # Position: equidistant from center.
    
    # Positions (x, y)
    # Front-Left (135 deg pos), Front-Right (45 deg pos), Back-Left (225 deg pos), Back-Right (315 deg pos)?
    # Or aligned with axes but rotated?
    # "center of the wheel should lies on a circle"
    
    # Let's place wheels at 45 degree positions on the circle too, to match the "square" symmetry.
    # FL: x = R*cos(135), y = R*sin(135)
    # FR: x = R*cos(45), y = R*sin(45)
    # BL: x = R*cos(225), y = R*sin(225)
    # BR: x = R*cos(315), y = R*sin(315)
    
    # Angles:
    # All wheels should help rotate the robot if spun in same direction.
    # If all wheels spin "clockwise" (relative to their own axis), they should produce torque.
    # To make the robot rotate, the wheel forces should be tangential to the circle.
    # If the wheel is at 45 degrees (FR), the tangent is at 135 degrees.
    # So the wheel axis should be radial (45 degrees)?
    # If the wheel axis is radial, the wheel rolls tangentially.
    # So at FR (45 deg pos), yaw should be 45 deg (pointing outward).
    # Then the wheel rolls along the tangent (135 deg vector).
    
    wheels = {
        "front_right": {"angle_deg": 45},
        "front_left":  {"angle_deg": 135},
        "rear_left":   {"angle_deg": 225},
        "rear_right":  {"angle_deg": 315},
    }

    urdf_content = f"""<?xml version="1.0"?>
<robot name="square_robot">
  
  <!-- Base Link -->
  <link name="base_link">
    <visual>
      <geometry>
        <box size="{body_width} {body_width} {body_height}"/>
      </geometry>
      <material name="blue">
        <color rgba="0 0 0.8 1"/>
      </material>
    </visual>
    <collision>
      <geometry>
        <box size="{body_width} {body_width} {body_height}"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="{mass_body}"/>
      <inertia ixx="{mass_body/12 * (body_width**2 + body_height**2)}" ixy="0" ixz="0" 
               iyy="{mass_body/12 * (body_width**2 + body_height**2)}" iyz="0" 
               izz="{mass_body/12 * (body_width**2 + body_width**2)}"/>
    </inertial>
  </link>
"""
    
    # Wheel Moment of Inertia (Cylinder)
    # Izz = 0.5 * m * r^2
    # Ixx = Iyy = 1/12 * m * (3*r^2 + h^2)
    wheel_izz = 0.5 * wheel_mass * (wheel_radius**2)
    wheel_ixx_iyy = (1.0/12.0) * wheel_mass * (3*(wheel_radius**2) + wheel_width**2)

    for name, data in wheels.items():
        angle_rad = math.radians(data['angle_deg'])
        
        # Position on circle
        x_pos = R * math.cos(angle_rad)
        y_pos = R * math.sin(angle_rad)
        z_pos = -0.05 # Slightly below body
        
        # Orientation
        # If we want the wheel axis to be radial, we rotate the joint by 'angle_rad'.
        # The wheel cylinder itself is usually defined with axis along Z in standard cylinder primitive, 
        # but in visual/collision we often rotate it to XY.
        # In URDF <joint>, axis="0 1 0" means it rotates around local Y.
        # If we rotate the joint frame by 'angle_rad' around Z (yaw), then the local X/Y axes rotate.
        # If we want the axis to be radial (pointing out from center), that coincides with the position vector direction.
        # So specific yaw = angle_rad.
        # And we use axis="1 0 0" (local X) or "0 1 0" (local Y)?
        # Let's say we use axis="0 1 0" (Y axis of the wheel frame).
        # We need the Y axis of the wheel frame to point radially outward.
        # If we rotate the joint by yaw=angle_rad-pi/2, then local Y points at angle_rad.
        # Let's just use yaw = angle_rad, and assume axis is along X (radial)? 
        # Wait, if wheel rolls tangentially, the AXIS is radial.
        # If the axis is X, and we rotate frame by yaw=angle_rad, then X points to (cos(ang), sin(ang)). That's radial. Perfect.
        # So we use axis "1 0 0" and yaw=angle_rad.
        
        # Visual of wheel: Cylinder is usually required to be rotated to align with the joint axis.
        # If Joint Axis is X (1 0 0), we want the cylinder length to be along X.
        # Default Cylinder is along Z. So rotate visual by 90 deg around Y.
        
        yaw = angle_rad
        
        urdf_content += f"""
  <link name="{name}_wheel">
    <visual>
      <origin rpy="0 1.57079632679 0" xyz="0 0 0"/>
      <geometry>
        <cylinder length="{wheel_width}" radius="{wheel_radius}"/>
      </geometry>
      <material name="black">
        <color rgba="0.1 0.1 0.1 1"/>
      </material>
    </visual>
    <collision>
      <origin rpy="0 1.57079632679 0" xyz="0 0 0"/>
      <geometry>
        <cylinder radius="{wheel_radius}" length="{wheel_width}"/>
      </geometry>
      <friction lateral_friction="1.0"/>
      <!-- <friction lateral_friction="0.0"/> -->
    </collision>
    <inertial>
      <mass value="{wheel_mass}"/>
      <inertia ixx="{wheel_izz}" ixy="0" ixz="0" iyy="{wheel_ixx_iyy}" iyz="0" izz="{wheel_ixx_iyy}"/>
    </inertial>
  </link>

  <joint name="{name}_joint" type="continuous">
    <parent link="base_link"/>
    <child link="{name}_wheel"/>
    <origin xyz="{x_pos} {y_pos} {z_pos}" rpy="0 0 {yaw}"/>
    <axis xyz="1 0 0"/>
  </joint>
"""

    urdf_content += "</robot>"

    with open("robot.urdf", "w") as f:
        f.write(urdf_content)
    print("Created robot.urdf")


def get_base_height():
    """Return a suitable base Z so wheels sit on the ground when loading the URDF.

    This matches the geometry used when creating the URDF: wheel centers are
    placed at z = -wheel_offset and the wheel radius is used to compute
    the base_link origin height so wheel bottoms rest at z=0.
    """
    # These numbers mirror the values used in create_urdf above
    body_height = 0.1
    wheel_radius = 0.05
    return wheel_radius + body_height / 2.0

if __name__ == "__main__":
    create_urdf()
