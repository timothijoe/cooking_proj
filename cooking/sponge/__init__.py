"""White sponge V1. The material parameters are hypotheses pending physical measurement."""

from ..assets import ESSENTIAL, LOCAL, OUTPUTS

ASSETS = ESSENTIAL / "core/meshes/sponge_v1"
OUTPUT = OUTPUTS / "sponge_v1"
INTERPRETER = LOCAL / "runtime/sponge_v1/bin/python"
