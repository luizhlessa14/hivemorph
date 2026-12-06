"""Offline replay must not execute imported/embedded data as HTML."""
import re
import subprocess

from viz.export_html import export_html


def test_offline_html_escapes_data_and_reuses_webgl_buffer(tmp_path):
    path = tmp_path / 'replay.html'
    export_html({'name': '</script><script>alert(1)</script>'}, path)
    html = path.read_text(encoding='utf-8')
    assert '</script><script>alert' not in html
    assert '\\u003c/script>' in html
    assert not re.search(r'''(?:src|href)\s*=\s*["'](?:https?:)?//''', html, re.IGNORECASE)
    code = html.rsplit('<script>', 1)[1].split('</script>', 1)[0]
    assert code.count('gl.createBuffer(') == 1
    assert 'gl.createBuffer(' not in code.split('function render(now)', 1)[1]
    assert 'getContext(\'webgl2\'' in code
    script = tmp_path / 'viewer.js'
    script.write_text(code, encoding='utf-8')
    if __import__('shutil').which('node'):
        subprocess.run(['node', '--check', str(script)], check=True)
