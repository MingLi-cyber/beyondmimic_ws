import os
import subprocess
import xml.etree.ElementTree as ET
import glob


def urdf_to_mujoco():
    # Define paths
    script_dir = os.path.dirname(os.path.abspath(__file__))
    root_dir = os.path.abspath(os.path.join(script_dir, "../../.."))

    compile_bin = os.path.join(root_dir, "third_party/x86/mujoco/bin/compile")
    robot_dir = os.path.join(
        root_dir, "src/simulation/assets/resource/robot/dex_l1"
    )
    urdf_path = os.path.join(robot_dir, "urdf/dex_l1.urdf")
    xml_output_dir = os.path.join(robot_dir, "xml")
    mesh_dir = os.path.join(robot_dir, "meshes")

    if not os.path.exists(xml_output_dir):
        os.makedirs(xml_output_dir)

    temp_xml = os.path.join(xml_output_dir, "raw_compiled.xml")
    temp_compile_urdf = os.path.join(
        urdf_dir := os.path.dirname(urdf_path), "_dex_l1_compile_tmp.urdf"
    )

    # Build a map of all mesh/texture basenames to their full paths, prioritizing Visual folder.
    basename_to_path = {}
    for root_m, dirs, files in os.walk(mesh_dir):
        for f in files:
            ext = f.split(".")[-1].lower()
            if ext in ["obj", "stl", "dae", "mtl", "png", "jpg", "jpeg"]:
                path = os.path.join(root_m, f)
                is_visual = "Visual" in path
                if f not in basename_to_path or is_visual:
                    basename_to_path[f] = path

    def _find_supported_mesh(filename):
        basename = os.path.basename(filename)
        stem, _ = os.path.splitext(basename)
        candidates = [stem + ".obj", stem + ".stl", basename]
        for candidate in candidates:
            if candidate in basename_to_path:
                return candidate

        return basename

    # 0. Parse URDF to map link names to their visual and collision meshes
    print(f"Parsing URDF {urdf_path} for mesh mapping...")
    urdf_tree = ET.parse(urdf_path)
    urdf_root = urdf_tree.getroot()

    # MuJoCo compile may fail on some .dae meshes; rewrite to .stl/.obj when available.
    rewritten_mesh_count = 0
    for mesh_elem in urdf_root.iter("mesh"):
        filename = mesh_elem.get("filename")
        if not filename:
            continue
        supported_name = _find_supported_mesh(filename)
        if supported_name != filename:
            mesh_elem.set("filename", supported_name)
            rewritten_mesh_count += 1

    if rewritten_mesh_count > 0:
        ET.indent(urdf_tree, space="  ", level=0)
        urdf_tree.write(
            temp_compile_urdf, encoding="utf-8", xml_declaration=True
        )
        compile_input_path = temp_compile_urdf
        print(
            f"Rewrote {rewritten_mesh_count} mesh paths (.dae -> supported mesh) for MuJoCo compile."
        )
    else:
        compile_input_path = urdf_path
    link_to_visual = {}  # link_name -> visual_mesh_basename
    mesh_to_link = {}  # filename_no_ext -> link_name (for mjcf mesh rename)

    for link in urdf_root.findall("link"):
        link_name = link.get("name")

        # Visual
        vis_elem = link.find("visual")
        if vis_elem is not None:
            geom = vis_elem.find("geometry")
            if geom is not None:
                mesh = geom.find("mesh")
                if mesh is not None:
                    filename = mesh.get("filename")
                    if filename:
                        basename = os.path.basename(filename)
                        link_to_visual[link_name] = basename
                        name_no_ext = os.path.splitext(basename)[0]
                        mesh_to_link[name_no_ext] = link_name

        # Also map collision names to link names just in case MuJoCo used them
        coll_elem = link.find("collision")
        if coll_elem is not None:
            geom = coll_elem.find("geometry")
            if geom is not None:
                mesh = geom.find("mesh")
                if mesh is not None:
                    filename = mesh.get("filename")
                    if filename:
                        basename = os.path.basename(filename)
                        name_no_ext = os.path.splitext(basename)[0]
                        if name_no_ext not in mesh_to_link:
                            mesh_to_link[name_no_ext] = link_name

    # 1. Create temporary symlinks for meshes in the urdf directory
    symlinks = []
    print("Creating temporary symlinks for meshes and textures...")

    for basename, mesh_file in basename_to_path.items():
        link_path = os.path.join(urdf_dir, basename)
        if not os.path.lexists(link_path):
            try:
                os.symlink(mesh_file, link_path)
                symlinks.append(link_path)
            except Exception as e:
                print(f"Warning: Could not create symlink {link_path}: {e}")
        elif os.path.islink(link_path):
            # Already a symlink, track it for cleanup
            symlinks.append(link_path)

    # 2. Run compile binary
    print(f"Running MuJoCo compiler on {urdf_path}...")
    result = None
    try:
        result = subprocess.run(
            [compile_bin, os.path.basename(compile_input_path), temp_xml],
            cwd=urdf_dir,
            capture_output=True,
            text=True,
        )
        if result.returncode != 0:
            print("Error during MuJoCo compilation:")
            if result.stdout:
                print(result.stdout)
            if result.stderr:
                print(result.stderr)
    except Exception as e:
        print(f"Failed to run compile binary: {e}")

    # 3. Cleanup symlinks
    print("Cleaning up intermediate mesh symlinks...")
    for link in symlinks:
        if os.path.lexists(link):
            os.remove(link)

    if os.path.exists(temp_compile_urdf):
        os.remove(temp_compile_urdf)

    if not os.path.exists(temp_xml):
        if result is not None:
            if result.stdout:
                print("MuJoCo compile stdout:")
                print(result.stdout)
            if result.stderr:
                print("MuJoCo compile stderr:")
                print(result.stderr)
        print(f"Error: {temp_xml} was not generated.")
        return

    # 4. Parse the generated XML and split it
    print(f"Parsing generated XML: {temp_xml}")
    tree = ET.parse(temp_xml)
    root = tree.getroot()

    # Build link_name -> Visual STL file mapping from meshes/Visual directory
    # This ensures all meshes use STL files from the Visual folder
    link_to_visual_stl = {}
    visual_mesh_dir = os.path.join(robot_dir, "meshes/Visual")

    def find_link_name_for_stl(stl_basename):
        """根据 stl 文件名推断 link 名称"""
        name_no_ext = os.path.splitext(stl_basename)[0].lower()
        # 特殊映射表: stl文件名 -> link_name
        special_mappings = {
            "torso4": "torso_base_link",
            "buttock": "waist_yaw_link",
            "legs_base_link": "waist_roll_link",
            "left_leg_j1": "hip_pitch_l_j1_link",
            "left_leg_j2": "hip_roll_l_j2_link",
            "left_leg_j3": "hip_yaw_l_j3_link",
            "left_leg_j4": "knee_pitch_l_j4_link",
            "left_leg_j5": "ankle_pitch_l_j5_link",
            "left_leg_j6": "ankle_roll_l_j6_link",
            "right_leg_j1": "hip_pitch_r_j1_link",
            "right_leg_j2": "hip_roll_r_j2_link",
            "right_leg_j3": "hip_yaw_r_j3_link",
            "right_leg_j4": "knee_pitch_r_j4_link",
            "right_leg_j5": "ankle_pitch_r_j5_link",
            "right_leg_j6": "ankle_roll_r_j6_link",
            "head1": "head_yaw_j1_link",
            "head2": "head_pitch_j2_link",
            "arml1": "shoulder_pitch_l_j1_link",
            "arml2": "shoulder_roll_l_j2_link",
            "arml3": "elbow_pitch_l_j3_link",
            "arml4": "elbow_yaw_l_j4_link",
            "arml5": "wrist_pitch_l_j5_link",
            "arml6": "wrist_yaw_l_j6_link",
            "arml7": "wrist_roll_l_j7_link",
            "armr1": "shoulder_pitch_r_j1_link",
            "armr2": "shoulder_roll_r_j2_link",
            "armr3": "elbow_pitch_r_j3_link",
            "armr4": "elbow_yaw_r_j4_link",
            "armr5": "wrist_pitch_r_j5_link",
            "armr6": "wrist_yaw_r_j6_link",
            "armr7": "wrist_roll_r_j7_link",
        }
        if name_no_ext in special_mappings:
            return special_mappings[name_no_ext]
        return None

    for root_dir_visual, dirs, files in os.walk(visual_mesh_dir):
        for f in files:
            if f.lower().endswith(".stl"):
                full_path = os.path.join(root_dir_visual, f)
                rel_path = os.path.relpath(full_path, robot_dir)
                link_name = find_link_name_for_stl(f)
                if link_name:
                    link_to_visual_stl[link_name] = rel_path

    # Map for asset path resolution
    mesh_map = {}
    for bname, mpath in basename_to_path.items():
        rel_path = os.path.relpath(mpath, robot_dir)
        mesh_map[bname] = rel_path

    mjcf_mesh_rename = {}
    asset_tag = root.find("asset")
    if asset_tag is not None:
        for mesh in asset_tag.findall("mesh"):
            old_name = mesh.get("name")
            link_name = mesh_to_link.get(old_name)

            if link_name:
                mesh.set("name", link_name)
                mjcf_mesh_rename[old_name] = link_name

            # 优先使用 meshes/Visual 目录中的 stl 文件
            if link_name and link_name in link_to_visual_stl:
                mesh.set("file", "../" + link_to_visual_stl[link_name])
                continue

            # Fallback: use Visual mesh from URDF if available
            if link_name in link_to_visual:
                vis_basename = link_to_visual[link_name]
                if vis_basename in mesh_map:
                    mesh.set("file", "../" + mesh_map[vis_basename])
                    continue

            # Fallback: resolve using the mesh_map (which already prioritizes Visual)
            file_attr = mesh.get("file")
            if file_attr and file_attr in mesh_map:
                mesh.set("file", "../" + mesh_map[file_attr])
            elif old_name + ".obj" in mesh_map:
                mesh.set("file", "../" + mesh_map[old_name + ".obj"])
            elif old_name + ".stl" in mesh_map:
                mesh.set("file", "../" + mesh_map[old_name + ".stl"])
            elif old_name + ".dae" in mesh_map:
                mesh.set("file", "../" + mesh_map[old_name + ".dae"])

    for geom in root.iter("geom"):
        m_attr = geom.get("mesh")
        if m_attr in mjcf_mesh_rename:
            geom.set("mesh", mjcf_mesh_rename[m_attr])

    # Parse URDF joint limits and name mapping
    joint_to_limit = {}
    for joint in urdf_root.findall("joint"):
        joint_name = joint.get("name")
        limit_elem = joint.find("limit")
        if limit_elem is not None:
            lower = limit_elem.get("lower", "-3.14")
            upper = limit_elem.get("upper", "3.14")
            effort = limit_elem.get("effort", "100")

            # Use original joint name as key to match URDF precisely
            joint_to_limit[joint_name] = {
                "lower": lower,
                "upper": upper,
                "effort": effort,
            }

    # Save the original all_joints list for later use
    all_joint_limits = {}

    for joint in root.iter("joint"):
        j_name = joint.get("name")
        # Try to find limits for this joint (try case-insensitive matching if direct fail)
        if j_name in joint_to_limit:
            all_joint_limits[j_name] = joint_to_limit[j_name]
        elif j_name.upper() in joint_to_limit:
            all_joint_limits[j_name] = joint_to_limit[j_name.upper()]
        elif j_name.lower() in joint_to_limit:
            all_joint_limits[j_name] = joint_to_limit[j_name.lower()]
        else:
            # Fallback: default values
            all_joint_limits[j_name] = {
                "lower": "-3.14",
                "upper": "3.14",
                "effort": "100",
            }

    # a. assets.xml
    assets_tag = ET.Element("mujoco", {"model": "assets"})
    if asset_tag is not None:
        for child in list(asset_tag):
            assets_tag.append(child)

    # b. serial_actuators.xml
    actuators_tag = ET.Element("mujoco", {"model": "serial_actuators"})
    actuator_inner = ET.SubElement(actuators_tag, "actuator")
    for j_name, limits in all_joint_limits.items():
        ET.SubElement(
            actuator_inner,
            "motor",
            {
                "name": f"motor_{j_name}",
                "joint": j_name,
                "gear": "1",
                "ctrllimited": "true",
                "ctrlrange": f"{-float(limits['effort'])} {float(limits['effort'])}",
            },
        )

    # c. serial_sensors.xml
    sensors_tag = ET.Element("mujoco", {"model": "serial_sensor"})
    sensors_tag.append(
        ET.Comment(
            " !!! Do not change the order of these sensors unless you want to modify the mujuco `main.cc` "
        )
    )
    sensor_inner = ET.SubElement(sensors_tag, "sensor")

    # Sets base link states to the base site
    ET.SubElement(
        sensor_inner,
        "framequat",
        {"name": "base_link_quaternion", "objtype": "site", "objname": "base"},
    )
    ET.SubElement(
        sensor_inner,
        "framepos",
        {"name": "base_link_position", "objtype": "site", "objname": "base"},
    )
    ET.SubElement(
        sensor_inner,
        "framelinvel",
        {
            "name": "base_link_linear_velocity",
            "objtype": "site",
            "objname": "base",
        },
    )
    ET.SubElement(
        sensor_inner,
        "frameangvel",
        {
            "name": "base_link_angular_velocity",
            "objtype": "site",
            "objname": "base",
        },
    )

    # Sets imu link states to the imu site
    ET.SubElement(
        sensor_inner,
        "framequat",
        {"name": "imu_link_quaternion", "objtype": "site", "objname": "imu"},
    )
    ET.SubElement(
        sensor_inner,
        "framepos",
        {"name": "imu_link_position", "objtype": "site", "objname": "imu"},
    )
    ET.SubElement(
        sensor_inner,
        "framelinvel",
        {
            "name": "imu_link_linear_velocity",
            "objtype": "site",
            "objname": "imu",
        },
    )
    ET.SubElement(
        sensor_inner,
        "frameangvel",
        {
            "name": "imu_link_angular_velocity",
            "objtype": "site",
            "objname": "imu",
        },
    )

    # Sets imu states to the imu site
    ET.SubElement(
        sensor_inner,
        "framequat",
        {"name": "imu_quaternion", "objtype": "site", "objname": "imu"},
    )
    ET.SubElement(
        sensor_inner,
        "accelerometer",
        {
            "name": "imu_linear_acceleration",
            "noise": "0",
            "cutoff": "0",
            "site": "imu",
        },
    )
    ET.SubElement(
        sensor_inner,
        "gyro",
        {
            "name": "imu_angular_velocity",
            "noise": "0",
            "cutoff": "0",
            "site": "imu",
        },
    )

    # Sets force/torque states to the force/torque sensor site
    ET.SubElement(
        sensor_inner,
        "force",
        {"name": "force_left_foot", "site": "force_sensor_left_foot"},
    )
    ET.SubElement(
        sensor_inner,
        "torque",
        {"name": "torque_left_foot", "site": "torque_sensor_left_foot"},
    )
    ET.SubElement(
        sensor_inner,
        "force",
        {"name": "force_right_foot", "site": "force_sensor_right_foot"},
    )
    ET.SubElement(
        sensor_inner,
        "torque",
        {"name": "torque_right_foot", "site": "torque_sensor_right_foot"},
    )

    # d. serial_links.xml and main file
    links_tag = ET.Element("mujoco", {"model": "serial_links"})
    main_robot_tag = ET.Element("mujoco", {"model": "dex_l1"})

    def add_default_geom_class(parent, class_name, geom_attrs):
        default_elem = ET.SubElement(parent, "default", {"class": class_name})
        ET.SubElement(default_elem, "geom", geom_attrs)
        return default_elem

    def mark_mesh_geoms_visual(element):
        for geom in element.iter("geom"):
            if geom.get("class") is not None:
                continue
            if geom.get("type") == "mesh" or geom.get("mesh") is not None:
                geom.set("class", "visual")

    def mark_joints_class(element):
        for joint in element.iter("joint"):
            if joint.get("class") is None:
                joint.set("class", "joint")

    # User specified torso_base_link is the base
    base_name = "torso_base_link"

    for tag in ["compiler", "option", "default"]:
        elem = root.find(tag)
        if elem is not None:
            main_robot_tag.append(elem)

    if main_robot_tag.find("compiler") is None:
        ET.SubElement(
            main_robot_tag,
            "compiler",
            {
                "angle": "radian",
                "discardvisual": "false",
                "autolimits": "true",
                "eulerseq": "zyx",
            },
        )
    if main_robot_tag.find("option") is None:
        ET.SubElement(
            main_robot_tag,
            "option",
            {"timestep": "0.005", "tolerance": "1e-10"},
        )

    default_tag = main_robot_tag.find("default")
    if default_tag is None:
        default_tag = ET.SubElement(main_robot_tag, "default")

    ET.SubElement(
        ET.SubElement(default_tag, "default", {"class": "visual"}),
        "geom",
        {"contype": "0", "conaffinity": "0", "group": "2"},
    )
    ET.SubElement(
        ET.SubElement(default_tag, "default", {"class": "joint"}),
        "joint",
        {"damping": "0.6", "frictionloss": "0.2"},
    )

    # Base collision class with shared attributes
    collision_default = ET.SubElement(
        default_tag, "default", {"class": "collision"}
    )
    ET.SubElement(
        collision_default,
        "geom",
        {
            "contype": "1",
            "conaffinity": "1",
            "group": "3",
            "condim": "3",
            "friction": "0.8 0.005 0.0001",
        },
    )

    # Nested collision sub-classes (inherit base attributes)
    def add_nested_collision_class(parent, class_name, geom_attrs):
        """Add a collision sub-class that inherits base collision attributes"""
        default_elem = ET.SubElement(parent, "default", {"class": class_name})
        ET.SubElement(default_elem, "geom", geom_attrs)
        return default_elem

    # Foot collisions (no toe)
    add_nested_collision_class(
        collision_default,
        "collision_left_foot",
        {
            "type": "box",
            "size": "0.13 0.055 0.01",
            "pos": "0.025 0.0 -0.076",
        },
    )
    add_nested_collision_class(
        collision_default,
        "collision_right_foot",
        {
            "type": "box",
            "size": "0.13 0.055 0.01",
            "pos": "0.025 0.0 -0.076",
        },
    )
    # Base collisions
    add_nested_collision_class(
        collision_default,
        "collision_base_upper_box",
        {
            "type": "box",
            "size": "0.09 0.10 0.16",
            "pos": "0.02 0 0.20",
        },
    )
    add_nested_collision_class(
        collision_default,
        "collision_base_lower_box",
        {
            "type": "sphere",
            "size": "0.085",
            "pos": "-0.02 0 -0.12",
        },
    )
    # Head collision
    add_nested_collision_class(
        collision_default,
        "collision_head",
        {
            "type": "sphere",
            "size": "0.09",
            "pos": "0.02 0.0 0.13",
            "rgba": "0.804 0.361 0.031 0.5",
        },
    )
    # Hip collision
    add_nested_collision_class(
        collision_default,
        "collision_hip_left",
        {
            "type": "sphere",
            "size": "0.07",
            "pos": "0.0 0.0 0.03",
            "rgba": "0.804 0.361 0.031 0.5",
        },
    )
    add_nested_collision_class(
        collision_default,
        "collision_hip_right",
        {
            "type": "sphere",
            "size": "0.07",
            "pos": "0.0 0.0 0.03",
            "rgba": "0.804 0.361 0.031 0.5",
        },
    )
    # Knee collision
    add_nested_collision_class(
        collision_default,
        "collision_knee_left",
        {
            "type": "sphere",
            "size": "0.08",
            "pos": "0.0 -0.04 0.0",
            "rgba": "0.804 0.361 0.031 0.5",
        },
    )
    add_nested_collision_class(
        collision_default,
        "collision_knee_right",
        {
            "type": "sphere",
            "size": "0.08",
            "pos": "0.0 0.04 0.0",
            "rgba": "0.804 0.361 0.031 0.5",
        },
    )
    # Shoulder collision
    add_nested_collision_class(
        collision_default,
        "collision_shoulder",
        {
            "type": "sphere",
            "size": "0.045",
            "pos": "0.0 0.0 0.0",
            "rgba": "0.804 0.361 0.031 0.5",
        },
    )
    # Elbow collision
    add_nested_collision_class(
        collision_default,
        "collision_elbow",
        {
            "type": "sphere",
            "size": "0.06",
            "pos": "0.0 0.0 0.0",
            "rgba": "0.804 0.361 0.031 0.5",
        },
    )
    # Elbow end / wrist collision
    add_nested_collision_class(
        collision_default,
        "collision_elbow_end",
        {
            "type": "sphere",
            "size": "0.06",
            "pos": "0.0 0.0 0.0",
            "rgba": "0.804 0.361 0.031 0.5",
        },
    )

    asset_include = ET.SubElement(main_robot_tag, "asset")
    ET.SubElement(asset_include, "include", {"file": "assets.xml"})

    worldbody_orig = root.find("worldbody")
    worldbody_main = ET.SubElement(main_robot_tag, "worldbody")
    ET.SubElement(
        worldbody_main,
        "light",
        {
            "name": "spotlight",
            "mode": "targetbodycom",
            "target": base_name,
            "pos": "0 -1 2",
        },
    )

    # Create the root body (torso_base_link)
    root_body = ET.SubElement(
        worldbody_main, "body", {"name": base_name, "pos": "0 0 1.123"}
    )
    ET.SubElement(root_body, "freejoint")
    ET.SubElement(root_body, "site", {"name": "base", "pos": "0 0 0"})
    ET.SubElement(root_body, "site", {"name": "imu", "pos": "0 0 0"})

    # Move all content from worldbody_orig to either root_body or serial_links.xml
    if worldbody_orig is not None:
        # 1. Geoms that were at top level (torso geoms)
        for geom in worldbody_orig.findall("geom"):
            root_body.append(geom)

        # 2. Bodies that were at top level (arms, head, waist)
        for body in worldbody_orig.findall("body"):
            links_tag.append(body)

    mark_mesh_geoms_visual(root_body)
    mark_mesh_geoms_visual(links_tag)
    mark_joints_class(root_body)
    mark_joints_class(links_tag)

    ET.SubElement(root_body, "geom", {"class": "collision_base_upper_box"})
    ET.SubElement(root_body, "geom", {"class": "collision_base_lower_box"})

    # Add foot sites for sensors and collision geoms
    for body in links_tag.iter("body"):
        body_name = body.get("name")

        # Foot collisions (without toe)
        if body_name == "ankle_roll_l_j6_link":
            ET.SubElement(body, "geom", {"class": "collision_left_foot"})
            ET.SubElement(
                body, "site", {"name": "force_sensor_left_foot", "pos": "0 0 0"}
            )
            ET.SubElement(
                body,
                "site",
                {"name": "torque_sensor_left_foot", "pos": "0 0 0"},
            )
        elif body_name == "ankle_roll_r_j6_link":
            ET.SubElement(body, "geom", {"class": "collision_right_foot"})
            ET.SubElement(
                body,
                "site",
                {"name": "force_sensor_right_foot", "pos": "0 0 0"},
            )
            ET.SubElement(
                body,
                "site",
                {"name": "torque_sensor_right_foot", "pos": "0 0 0"},
            )
        # Leg collisions - hips
        elif body_name == "hip_roll_l_j2_link":
            ET.SubElement(body, "geom", {"class": "collision_hip_left"})
        elif body_name == "hip_roll_r_j2_link":
            ET.SubElement(body, "geom", {"class": "collision_hip_right"})
        # Leg collisions - knees
        elif body_name == "knee_pitch_l_j4_link":
            ET.SubElement(body, "geom", {"class": "collision_knee_left"})
        elif body_name == "knee_pitch_r_j4_link":
            ET.SubElement(body, "geom", {"class": "collision_knee_right"})
        # Arm collisions - shoulders
        elif body_name == "shoulder_roll_l_j2_link":
            ET.SubElement(body, "geom", {"class": "collision_shoulder"})
        elif body_name == "shoulder_roll_r_j2_link":
            ET.SubElement(body, "geom", {"class": "collision_shoulder"})
        # Arm collisions - elbows
        elif body_name == "elbow_pitch_l_j3_link":
            ET.SubElement(body, "geom", {"class": "collision_elbow"})
        elif body_name == "elbow_pitch_r_j3_link":
            ET.SubElement(body, "geom", {"class": "collision_elbow"})
        # Arm collisions - wrist/hand end
        elif body_name == "wrist_roll_l_j7_link":
            ET.SubElement(body, "geom", {"class": "collision_elbow_end"})
        elif body_name == "wrist_roll_r_j7_link":
            ET.SubElement(body, "geom", {"class": "collision_elbow_end"})
        # Head collision
        elif body_name == "head_yaw_j1_link":
            ET.SubElement(body, "geom", {"class": "collision_head"})

    # Add include to root_body
    ET.SubElement(root_body, "include", {"file": "serial_links.xml"})

    ET.SubElement(main_robot_tag, "include", {"file": "serial_actuators.xml"})
    ET.SubElement(main_robot_tag, "include", {"file": "serial_sensors.xml"})

    def save_xml(element, filename):
        path = os.path.join(xml_output_dir, filename)
        if hasattr(ET, "indent"):
            temp_tree = ET.ElementTree(element)
            ET.indent(temp_tree, space=" ")
            temp_tree.write(path, encoding="utf-8", xml_declaration=False)
        else:
            ET.ElementTree(element).write(path, encoding="utf-8")
        print(f"Saved {path}")

    save_xml(assets_tag, "assets.xml")
    save_xml(actuators_tag, "serial_actuators.xml")
    save_xml(sensors_tag, "serial_sensors.xml")
    save_xml(links_tag, "serial_links.xml")
    save_xml(main_robot_tag, "serial_dex_l1.xml")

    global_xml_path = os.path.join(
        root_dir, "src/simulation/assets/resource/dex_l1.xml"
    )
    global_xml_content = """<mujoco model="global_model">
  <include file="robot/dex_l1/xml/serial_dex_l1.xml"/>
  <include file="environment/ground.xml"/>
</mujoco>
"""
    with open(global_xml_path, "w") as f:
        f.write(global_xml_content)
    print(f"Saved {global_xml_path}")

    if os.path.exists(temp_xml):
        os.remove(temp_xml)
    print("\nConversion complete!")


if __name__ == "__main__":
    urdf_to_mujoco()
