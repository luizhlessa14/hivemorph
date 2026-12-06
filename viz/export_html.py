"""Export a preliminary standalone, read-only position replay."""
import json
from pathlib import Path


def export_html(trace, destination):
    # Escape '<' to prevent a JSON string from terminating the script element.
    payload = json.dumps(trace, allow_nan=False, separators=(',', ':')).replace('<', '\\u003c')
    template = Path(__file__).with_name('replay_template.html').read_text(encoding='utf-8')
    Path(destination).write_text(template.replace('__TRACE_JSON__', payload), encoding='utf-8')
