from pathlib import Path

ASSET_DIR = Path(__file__).resolve().parent.as_posix()
MOTION_DIR = (Path(__file__).resolve().parent / "motions").as_posix()
DEFAULT_MOTION_FILE = (Path(__file__).resolve().parent / "motions" / "motion.npz").as_posix()
