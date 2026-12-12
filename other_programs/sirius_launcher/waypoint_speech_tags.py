"""Load the shared tag catalog in the Launcher and the standalone Face worker."""
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path

# These processes may run outside the ROS Python environment.
source = (Path(__file__).resolve().parents[2]
          / 'src/sirius/sirius_navigation/sirius_navigation/waypoint_speech_tags.py')
spec = spec_from_file_location('sirius_waypoint_speech_tags', source)
catalog = module_from_spec(spec)
spec.loader.exec_module(catalog)
normalize_speech = catalog.normalize_speech
speech_tag_options = catalog.speech_tag_options
