"""Export the reviewed Unity revision with a repeatable keyboard-input trace."""
import argparse
import subprocess
import tempfile
import zipfile
from pathlib import Path


REVISION = "68bd95b9b9c65698fe0680de4ea5754082a21abf"


def prepare(destination):
    root = Path(__file__).resolve().parents[1]
    destination.mkdir(parents=True, exist_ok=False)
    with tempfile.TemporaryFile() as archive:
        subprocess.run(["git", "archive", "--format=zip", REVISION, "Autonomous Boat"],
                       cwd=root, stdout=archive, check=True)
        archive.seek(0)
        with zipfile.ZipFile(archive) as files:
            files.extractall(destination)
    scripts = destination / "Autonomous Boat/Assets/Scripts"
    # Preserve script GUIDs while resolving the original duplicate camera class
    # and making serialized MonoBehaviour names match their script assets.
    for stem, old in [("BoatCameraFollow", "BoatOrbitCamera"), ("CameraCycle", "CameraSwitcher"),
                      ("Floaters", "Floater"), ("buoyFloaters", "buoyFloater"),
                      ("Movement", "BoatDifferentialArrows")]:
        path = scripts / (stem + ".cs")
        path.write_bytes(path.read_bytes().replace(f"class {old} :".encode(),
                                                   f"class {stem} :".encode()))
    path = scripts / "BoatSimpleDifferential.cs"
    path.write_text(path.read_text().replace("Input.GetKey(", "BaselineRecorder.Key("))
    (scripts / "BaselineRecorder.cs").write_bytes(
        (Path(__file__).parent / "BaselineRecorder.cs").read_bytes())
    print(destination / "Autonomous Boat")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("new_directory", type=Path)
    prepare(parser.parse_args().new_directory)
