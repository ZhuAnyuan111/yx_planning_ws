import json
from pathlib import Path
from typing import Any, Dict, Optional


APP_DIR = Path.home() / ".nas_data_tool"
CONFIG_PATH = APP_DIR / "config.json"


def load_config() -> Dict[str, Any]:
    try:
        if not CONFIG_PATH.exists():
            return {}
        return json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    except Exception:
        return {}


def save_config(config: Dict[str, Any]) -> bool:
    try:
        APP_DIR.mkdir(parents=True, exist_ok=True)
        CONFIG_PATH.write_text(json.dumps(config, ensure_ascii=False, indent=2), encoding="utf-8")
    except OSError:
        return False
    return True


def get_last_root() -> Optional[Path]:
    root = load_config().get("last_root")
    return Path(root) if root else None


def set_last_root(root: Path) -> bool:
    config = load_config()
    config["last_root"] = str(root)
    return save_config(config)
