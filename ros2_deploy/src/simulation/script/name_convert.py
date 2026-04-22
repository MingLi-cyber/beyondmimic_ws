import csv
import xml.etree.ElementTree as ET
import os
from typing import Dict


def convert_urdf():
    # Define file paths relative to the script's location
    script_dir = os.path.dirname(os.path.abspath(__file__))
    csv_path = os.path.join(script_dir, "name_convert.csv")
    input_urdf = os.path.join(
        script_dir,
        "../assets/resource/robot/dex_l1/urdf/DexforceL1V010.urdf",
    )
    output_urdf = os.path.join(
        script_dir,
        "../assets/resource/robot/dex_l1/urdf/dex_l1_name_converted.urdf",
    )

    joint_map: Dict[str, str] = {}
    link_map: Dict[str, str] = {}

    # 1. Parse the CSV mapping
    if not os.path.exists(csv_path):
        print(f"Error: {csv_path} not found.")
        return

    with open(csv_path, mode="r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            jb = row.get("joint_name_before", "")
            ja = row.get("joint_name_after", "")
            lb = row.get("link_name_before", "")
            la = row.get("link_name_after", "")

            if jb and jb != "-" and ja:
                joint_map[jb] = ja
            if lb and lb != "-" and la:
                link_map[lb] = la

    # 2. Parse the URDF XML
    if not os.path.exists(input_urdf):
        print(f"Error: {input_urdf} not found.")
        return

    # Register namespaces if any (usually URDF doesn't use them strictly in the root)
    tree = ET.parse(input_urdf)
    root = tree.getroot()

    # 3. Update Link names
    for link in root.findall("link"):
        name = link.get("name")
        if name is not None and name in link_map:
            link.set("name", link_map[name])

    # 4. Update Joint names and their parent/child link references
    for joint in root.findall("joint"):
        name = joint.get("name")
        if name is not None and name in joint_map:
            joint.set("name", joint_map[name])

        parent = joint.find("parent")
        if parent is not None:
            p_link = parent.get("link")
            if p_link is not None and p_link in link_map:
                parent.set("link", link_map[p_link])

        child = joint.find("child")
        if child is not None:
            c_link = child.get("link")
            if c_link is not None and c_link in link_map:
                child.set("link", link_map[c_link])

    # 5. Make each collision use the corresponding visual mesh
    for link in root.findall("link"):
        visual_meshes: list[ET.Element] = []
        for visual in link.findall("visual"):
            geometry = visual.find("geometry")
            if geometry is None:
                continue
            visual_mesh = geometry.find("mesh")
            if visual_mesh is not None and visual_mesh.get("filename"):
                visual_meshes.append(visual_mesh)

        if not visual_meshes:
            continue

        collisions = link.findall("collision")
        for idx, collision in enumerate(collisions):
            src_mesh: ET.Element = (
                visual_meshes[idx]
                if idx < len(visual_meshes)
                else visual_meshes[0]
            )

            geometry = collision.find("geometry")
            if geometry is None:
                geometry = ET.SubElement(collision, "geometry")

            dst_mesh = geometry.find("mesh")
            if dst_mesh is None:
                dst_mesh = ET.SubElement(geometry, "mesh")

            dst_mesh.attrib.clear()
            for key, value in src_mesh.attrib.items():
                dst_mesh.set(str(key), str(value))

    # 6. Write the result to dex_l1.urdf
    # We use a simple indentation to make it somewhat readable
    ET.indent(tree, space="  ", level=0)
    tree.write(output_urdf, encoding="utf-8", xml_declaration=True)

    print(f"Successfully converted {input_urdf} to {output_urdf}")


if __name__ == "__main__":
    convert_urdf()
