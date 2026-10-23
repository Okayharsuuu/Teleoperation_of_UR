import socket
import json
import time
import threading
import numpy as np
import genesis as gs
import tkinter as tk
import serial

# =====================================================================
# SYSTEM CONFIGURATION & DYNAMIC REACH GUARDRAILS
# =====================================================================
TABLE2_Y_OFFSET = -1.5
ROBOT_BASE_Z = 0.375
MAX_REACH = 1.30
MIN_REACH = 0.25

target_x = 0.4
target_y = TABLE2_Y_OFFSET  
target_z = 0.45

virtual_roll = 0.0
virtual_pitch = 0.0

last_mouse_x = 0
last_mouse_y = 0
is_dragging_left = False
is_dragging_right = False

last_valid_joints = None

# Thread-safe register for incoming hardware sensor packets
imu_quaternion = [1.0, 0.0, 0.0, 0.0]

# =====================================================================
# WIRED USB HARDWARE BACKGROUND TELEMETRY LISTENER
# =====================================================================
def telemetry_serial_receiver():
    global imu_quaternion
    serial_port = '/dev/ttyUSB0' 
    baud_rate = 115200
    print(f"🔌 Opening Wired USB Connection on {serial_port}...")
    try:
        ser = serial.Serial(serial_port, baud_rate, timeout=0.1)
        ser.reset_input_buffer()
        while True:
            if ser.in_waiting > 0:
                line = ser.readline().decode('utf-8', errors='ignore').strip()
                parts = line.split(',')
                if len(parts) == 4:
                    try:
                        w, x, y, z = map(float, parts)
                        imu_quaternion = [w, x, y, z]
                    except ValueError:
                        pass
    except Exception as e:
        print(f"❌ Serial Interface Error: {e}")

# =====================================================================
# DYNAMIC POSITION CONTROLLER
# =====================================================================
def start_6dof_mouse_plugin():
    global target_x, target_y, target_z, virtual_roll, virtual_pitch
    global last_mouse_x, last_mouse_y, is_dragging_left, is_dragging_right
    
    root = tk.Tk()
    root.title("RTX 5060 Accelerated 6-DOF Pad + Live IMU")
    root.geometry("450x280+100+100")
    
    instructions = (
        "AMPED SPHERICAL TELEOPERATION PAD (GPU ACTIVE)\n\n"
        "• LEFT-CLICK & DRAG: Move CAD Horizontally (X / Y Plane)\n"
        "• SCROLL WHEEL: Move CAD Vertically (Z Axis)\n"
        "• PHYSICAL IMU SENSOR: Direct Real-Time Orientation Override"
    )
    
    label = tk.Label(root, text=instructions, font=("Arial", 10, "bold"), fg="#006400", justify="left")
    label.pack(pady=10)

    pad = tk.Canvas(root, width=400, height=100, bg="#eaeaea", highlightthickness=2)
    pad.pack()

    def on_click(event):
        global last_mouse_x, last_mouse_y, is_dragging_left, is_dragging_right
        last_mouse_x = event.x
        last_mouse_y = event.y
        if event.num == 1:   is_dragging_left = True
        elif event.num == 3: is_dragging_right = True

    def apply_spherical_guardrail():
        global target_x, target_y, target_z
        rx = target_x
        ry = target_y - TABLE2_Y_OFFSET
        rz = (target_z + 0.18) - ROBOT_BASE_Z  
        current_radius = np.sqrt(rx**2 + ry**2 + rz**2)
        if current_radius > MAX_REACH:
            scale = MAX_REACH / current_radius
            target_x *= scale
            target_y = (ry * scale) + TABLE2_Y_OFFSET
            target_z = ((rz * scale) + ROBOT_BASE_Z) - 0.18
        elif current_radius < MIN_REACH:
            scale = MIN_REACH / current_radius
            target_x *= scale
            target_y = (ry * scale) + TABLE2_Y_OFFSET
            target_z = ((rz * scale) + ROBOT_BASE_Z) - 0.18

    def on_drag(event):
        global target_x, target_y, virtual_roll, virtual_pitch, last_mouse_x, last_mouse_y
        dx = event.x - last_mouse_x
        dy = event.y - last_mouse_y
        if is_dragging_left:
            target_x += dy * 0.0025  
            target_y += dx * 0.0025  
            apply_spherical_guardrail()  
        elif is_dragging_right:
            virtual_roll  += dx * 0.004
            virtual_pitch -= dy * 0.004
        last_mouse_x = event.x
        last_mouse_y = event.y

    def on_release(event):
        global is_dragging_left, is_dragging_right
        if event.num == 1:   is_dragging_left = False
        elif event.num == 3: is_dragging_right = False

    def on_mouse_wheel(event):
        global target_z
        if event.num == 4 or event.delta > 0:
            target_z += 0.012
        elif event.num == 5 or event.delta < 0:
            target_z -= 0.012
        if target_z < 0.35: target_z = 0.35
        apply_spherical_guardrail()

    pad.bind("<Button-1>", on_click)
    pad.bind("<B1-Motion>", on_drag)
    pad.bind("<ButtonRelease-1>", on_release)
    pad.bind("<Button-3>", on_click)
    pad.bind("<B3-Motion>", on_drag)
    pad.bind("<ButtonRelease-3>", on_release)
    
    root.bind("<MouseWheel>", on_mouse_wheel)  
    root.bind("<Button-4>", on_mouse_wheel)    
    root.bind("<Button-5>", on_mouse_wheel)    
    root.mainloop()

# =====================================================================
# STANDARD QUATERNION MATHEMATICS UTILITY (HAMILTON PRODUCT)
# =====================================================================
def quaternion_multiply(q1, q2):
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    w = w1*w2 - x1*x2 - y1*y2 - z1*z2
    x = w1*x2 + x1*w2 + y1*z2 - z1*y2
    y = w1*y2 - x1*z2 + y1*w2 + z1*x2
    z = w1*z2 + x1*y2 - y1*x2 + z1*w2
    return [w, x, y, z]

# =====================================================================
# INITIALIZE GPU ACCELERATED GENESIS SIMULATION
# =====================================================================
gs.init(backend=gs.gpu)  

scene = gs.Scene(
    sim_options = gs.options.SimOptions(dt=0.002, gravity=(0, 0, -9.81)),
    viewer_options = gs.options.ViewerOptions(
        camera_pos=(3.0, -2.5, 2.0), camera_lookat=(0.0, -0.6, 0.5), camera_fov=52
    ),
    vis_options = gs.options.VisOptions(
        show_world_frame=True, plane_reflection=True, ambient_light=(0.4, 0.4, 0.4)
    ),
    show_viewer = True,
)

floor = scene.add_entity(
    gs.morphs.Plane(), 
    surface=gs.surfaces.Rough(color=(0.4, 0.4, 0.4))
)
back_wall = scene.add_entity(
    gs.morphs.Box(pos=(0, 1.5, 1.0), size=(5.0, 0.05, 2.0), fixed=True), 
    surface=gs.surfaces.Rough(color=(0.9, 0.9, 0.9))
)

table_top_1 = scene.add_entity(
    gs.morphs.Box(pos=(0.0, 0.0, 0.35), size=(1.2, 0.8, 0.05), fixed=True), 
    surface=gs.surfaces.Smooth(color=(0.6, 0.4, 0.2))
)
for lx, ly, lz in [(0.55, 0.35, 0.175), (-0.55, 0.35, 0.175), (0.55, -0.35, 0.175), (-0.55, -0.35, 0.175)]:
    scene.add_entity(
        gs.morphs.Box(pos=(lx, ly, lz), size=(0.05, 0.05, 0.35), fixed=True), 
        surface=gs.surfaces.Smooth(color=(0.5, 0.3, 0.1))
    )

table_top_2 = scene.add_entity(
    gs.morphs.Box(pos=(0.0, TABLE2_Y_OFFSET, 0.35), size=(1.2, 0.5, 0.05), fixed=True), 
    surface=gs.surfaces.Smooth(color=(0.3, 0.4, 0.5))
)
for lx, ly, lz in [(0.55, -1.3, 0.175), (-0.55, -1.3, 0.175), (0.55, -1.7, 0.175), (-0.55, -1.7, 0.175)]:
    scene.add_entity(
        gs.morphs.Box(pos=(lx, ly, lz), size=(0.05, 0.05, 0.35), fixed=True), 
        surface=gs.surfaces.Smooth(color=(0.2, 0.3, 0.4))
    )

robot = scene.add_entity(
    gs.morphs.USD(file="ur10_instanceable.usd", pos=(0.0, 0.0, 0.375), fixed=True, requires_jac_and_IK=True)
)
probe_cad = scene.add_entity(
    gs.morphs.Mesh(file="Final_Probe_CAD.stl", pos=(0.4, TABLE2_Y_OFFSET, 0.45), scale=(0.001, 0.001, 0.001), fixed=True), 
    surface=gs.surfaces.Smooth(color=(0.1, 0.8, 0.1))
)

scene.build()

PROBE_LINK_NAME = "/ur10/ee_link" 
end_effector_link = robot.get_link(PROBE_LINK_NAME)
last_valid_joints = robot.get_dofs_position()

# =====================================================================
# THREAD DISPATCH REGION
# =====================================================================
print("🧵 Spawning safe execution threads...")
ui_thread = threading.Thread(target=start_6dof_mouse_plugin, daemon=True)
ui_thread.start()

serial_thread = threading.Thread(target=telemetry_serial_receiver, daemon=True)
serial_thread.start()

print("\n" + "="*70)
print("GPU IMU TELEMETRY ENGINE RUNNING | UR RED-AXIS ORIENTATION INVERSION FIXED")
print("="*70 + "\n")

time.sleep(0.5)

# =====================================================================
# HIGH-PRECISION LIVE HARDWARE ALIGNMENT & CONTROL LOOP
# =====================================================================
while True:
    try:
        w_imu, x_imu, y_imu, z_imu = imu_quaternion
        raw_sensor_quat = [w_imu, x_imu, y_imu, z_imu]
        
        # 🔄 MOUNT CORRECTION TRANSFORMATION 
        # Base: Converts vertical physical mount back to horizontal with a 90 deg Roll (X-axis).
        # Flip: Adds a 180 deg Roll (X-axis) flip to invert the alignment.
        q_90_roll = [0.7071, 0.7071, 0.0, 0.0]
        q_180_roll_flip = [0.0, 1.0, 0.0, 0.0]
        
        q_vertical_to_horizontal = quaternion_multiply(q_90_roll, q_180_roll_flip)
        mapped_sensor_quat = quaternion_multiply(raw_sensor_quat, q_vertical_to_horizontal)
        
        # 🔄 DIRECTION FIX: Invert Red (X) and Green (Y) virtual axis directions
        # This keeps the CAD model reacting correctly to physical device movements.
        mapped_sensor_quat[1] = -mapped_sensor_quat[1]  # Invert Roll (X-axis / Red)
        mapped_sensor_quat[2] = -mapped_sensor_quat[2]  # Invert Pitch (Y-axis / Green)
        
        # -------------------------------------------------------------
        # DOWNSTREAM CODE (WITH SELECTIVE ROBOT AXIS ADJUSTMENT)
        # -------------------------------------------------------------
        
        # 1. BASE DOWNWARD CORRECTION
        # Create a specific mapped quaternion for the robot arm.
        # Since the robot arm's red (X) axis was moving in reverse compared to CAD,
        # we flip its X component back (multiplied by -1) before processing.
        robot_mapped_quat = list(mapped_sensor_quat)
        robot_mapped_quat[1] = -robot_mapped_quat[1]  # Flip UR Roll (Red Axis) direction back
        
        q_downward_fix = [0.7071, 0.0, 0.7071, 0.0]
        base_robot_quat = quaternion_multiply(robot_mapped_quat, q_downward_fix)
        
        # 2. 180-DEGREE LOCAL WRIST INVERSION
        q_180_flip = [0.0, 1.0, 0.0, 0.0]
        robot_quat = quaternion_multiply(q_180_flip, base_robot_quat)
        
        # 3. CAD PROBE ALIGNMENT (Unmodified, stays synchronized)
        q_usd_downward_base = [0.0, 0.0, 1.0, 0.0]
        cad_quat = quaternion_multiply(mapped_sensor_quat, q_usd_downward_base)  

        cad_pos = [target_x, target_y, target_z]
        probe_cad.set_pos(cad_pos)
        probe_cad.set_quat(cad_quat)

        arm_pos = [target_x, target_y - TABLE2_Y_OFFSET, target_z + 0.18]

        joint_angles = robot.inverse_kinematics(
            link=end_effector_link,
            pos=arm_pos,
            quat=robot_quat
        )
        
        if joint_angles is not None and not np.isnan(joint_angles.cpu().numpy() if hasattr(joint_angles, 'cpu') else joint_angles).any():
            robot.set_dofs_position(joint_angles)
            last_valid_joints = joint_angles.clone()
        else:
            if last_valid_joints is not None:
                robot.set_dofs_position(last_valid_joints)

        scene.step()

    except gs.GenesisException as e:
        if "Viewer closed" in str(e):
            print("\nSimulator window closed. Exiting workspace...")
            break
        else:
            print(f"Engine exception encountered: {e}")
            break
    except KeyboardInterrupt:
        print("\nShutting down Simulation environment...")
        break
    except Exception as e:
        if last_valid_joints is not None:
            robot.set_dofs_position(last_valid_joints)
        time.sleep(0.001)
