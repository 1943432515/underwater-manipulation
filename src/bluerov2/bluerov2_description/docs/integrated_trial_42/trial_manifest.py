"""Read the evaluator manifest from passive observers."""
import json


def trial_has_ended(path):
    try:
        status = json.loads(path.read_text())['status']
    except FileNotFoundError:
        # WSL's shared mount can briefly hide the manifest during replacement.
        return False
    return status != 'running'
