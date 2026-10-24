"""Select the installed Isaac experience without importing Kit."""
import os
from pathlib import Path


def select_installed_experience(args) -> None:
    """Keep explicit CLI choices; otherwise use the launcher's tested base app."""
    path=os.environ.get("SAARTHI_ISAAC_EXPERIENCE")
    if not getattr(args,"experience",None) and path:
        args.experience=str(Path(path).resolve(strict=True))
