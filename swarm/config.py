"""Loads config.yaml. Set CERBERUS_CONFIG to use a different file."""
import os
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent


def load():
    with open(os.environ.get('CERBERUS_CONFIG', ROOT / 'config.yaml')) as f:
        return yaml.safe_load(f)
