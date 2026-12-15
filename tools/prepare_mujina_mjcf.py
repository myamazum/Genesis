"""Build a local-only MJCF from a user-supplied RT Mujina ROS checkout.

No source XML, CAD meshes, or textures are distributed by this script.
"""

import argparse
import copy
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

SOURCE_REVISION = "7708dee6cfa099e175bae8092b8ce0c3d1a4ccb1"
SOURCE_URL = "https://github.com/rt-net/mujina_ros"
CAD_URL = "https://github.com/noriakinakagawa/Mujina_Hardware"


def prepare_model(source: Path, output: Path) -> None:
    source = source.resolve()
    output = output.resolve()
    genesis_repo = Path(__file__).resolve().parents[1]
    if output.is_relative_to(genesis_repo):
        raise ValueError("Generate the model outside the Genesis repository to avoid committing third-party assets.")
    if output.suffix.lower() != ".xml":
        raise ValueError("Output must be an XML file.")
    revision = subprocess.check_output(["git", "-C", str(source), "rev-parse", "HEAD"], text=True).strip()
    if revision != SOURCE_REVISION:
        raise ValueError(f"Expected {SOURCE_URL} commit {SOURCE_REVISION}, got {revision}.")
    paths = ("mujina_control/models", "mujina_description/urdf", "mujina_description/meshes/visual", "LICENSE")
    if subprocess.check_output(["git", "-C", str(source), "status", "--porcelain", "--", *paths], text=True).strip():
        raise ValueError("The source model checkout has local modifications.")
    model_dir = source / "mujina_control" / "models"
    root = ET.parse(model_dir / "mujina.xml").getroot()
    scene = ET.parse(model_dir / "scene.xml").getroot()
    description = source / "mujina_description"
    links = {
        link.attrib["name"]: link for link in ET.parse(description / "urdf" / "mujina.urdf").getroot().findall("link")
    }

    root.insert(
        0,
        ET.Comment(
            f" Generated locally from {SOURCE_URL} at {SOURCE_REVISION}. "
            "RT Corporation credits Noriaki Nakagawa for CAD. "
            f"CAD origin: {CAD_URL} (CC BY-SA 4.0). "
            "Upstream ROS repository is MIT; downstream CAD redistribution permission is not verified. "
            "Keep this generated file local; do not commit or redistribute without clarifying rights. "
            "Adaptation: combine source robot and scene actuators; attach visual-only URDF meshes. "
        ),
    )
    compiler = root.find("compiler")
    option = scene.find("option")
    actuator = scene.find("actuator")
    if compiler is None or option is None or actuator is None:
        raise ValueError("Missing expected compiler, option or actuator definition.")
    compiler.set("meshdir", (description / "meshes" / "visual").as_posix())
    root.insert(2, copy.deepcopy(option))
    assets = ET.Element("asset")
    root.insert(3, assets)
    root.append(copy.deepcopy(actuator))

    for body in root.iter("body"):
        name = body.attrib["name"]
        link = links["Base" if name == "base_link" else name]
        mesh = link.find("visual/geometry/mesh")
        if mesh is None or link.find("visual/origin") is not None:
            raise ValueError(f"Unexpected visual mesh or transform for {name}.")
        file = Path(mesh.attrib["filename"]).name
        if not (description / "meshes" / "visual" / file).is_file():
            raise FileNotFoundError(file)
        mesh_name = f"{name}_mesh"
        ET.SubElement(assets, "mesh", name=mesh_name, file=file, scale=mesh.attrib.get("scale", "1 1 1"))
        # Preserve collision shapes while displaying the URDF's visual mesh.
        collision_geoms = body.findall("geom")
        for geom in collision_geoms:
            geom.set("group", "3")
        if name.endswith("_calf") and collision_geoms:
            collision_geoms[-1].set("group", "0")  # Preserve visible foot tip.
        geom = ET.Element(
            "geom",
            name=f"{name}_visual",
            type="mesh",
            mesh=mesh_name,
            group="2",
            contype="0",
            conaffinity="0",
            density="0",
            rgba="0.9 0.9 0.9 1",
        )
        # Keep visual geometry before child bodies, as in the original model.
        index = next((i for i, child in enumerate(body) if child.tag == "body"), len(body))
        body.insert(index, geom)
    ET.indent(root, space="  ")
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("x", encoding="utf-8") as file:
        file.write(ET.tostring(root, encoding="unicode") + "\n")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--source", required=True, type=Path, help="Local checkout of the pinned rt-net/mujina_ros revision"
    )
    parser.add_argument("--output", required=True, type=Path, help="New XML file outside the Genesis checkout")
    args = parser.parse_args()
    prepare_model(args.source, args.output)
    print(f"Local model prepared: {args.output.resolve()}")
    print("Do not redistribute the generated model or meshes without confirming the applicable CAD permissions.")


if __name__ == "__main__":
    main()
