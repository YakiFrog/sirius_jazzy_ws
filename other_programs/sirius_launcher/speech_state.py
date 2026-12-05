"""Shared live speech caption state for the Launcher header."""
import json
import os
import tempfile
import time
from pathlib import Path


def state_path():
    return Path(os.getenv('SIRIUS_SPEECH_STATE') or '/tmp/sirius_launcher_speech.json')


def _write(data):
    path = state_path()
    path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    with tempfile.NamedTemporaryFile(
            'w', encoding='utf-8', dir=path.parent,
            prefix='.speech-state-', delete=False) as stream:
        temporary = Path(stream.name)
        try:
            json.dump(data, stream, ensure_ascii=False)
            stream.flush()
            os.fsync(stream.fileno())
            os.replace(temporary, path)
        finally:
            temporary.unlink(missing_ok=True)
    try:
        os.chmod(path, 0o600)
    except OSError:
        pass


def publish(speech_id, text, source='speech'):
    now = time.time()
    _write({
        'id': speech_id,
        'text': text,
        'source': source,
        'active': True,
        'started_at': now,
        'updated_at': now,
        'expires_at': now + 120.0,
    })


def finish(speech_id):
    try:
        data = json.loads(state_path().read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return
    if not isinstance(data, dict) or data.get('id') != speech_id:
        return
    now = time.time()
    data.update(active=False, updated_at=now, finished_at=now)
    _write(data)


def snapshot():
    try:
        data = json.loads(state_path().read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return {'active': False, 'text': ''}
    if not isinstance(data, dict):
        return {'active': False, 'text': ''}
    now = time.time()
    expires = float(data.get('expires_at') or 0)
    active = bool(data.get('active')) and now < expires
    return {
        'active': active,
        'text': str(data.get('text') or ''),
        'source': str(data.get('source') or ''),
        'started_at': data.get('started_at'),
        'updated_at': data.get('updated_at'),
    }
