import importlib
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def test_restart_all_restores_recorded_domain_and_command(monkeypatch):
    web = importlib.import_module('web_server')
    monkeypatch.setattr(web, 'BUTTONS', {'alpha': 'ros2 launch alpha', 'beta': 'ros2 launch beta'})
    monkeypatch.setattr(web, 'running_program_names', lambda: ['alpha', 'beta'])
    monkeypatch.setattr(web, 'launch_specs_snapshot', lambda: {
        'alpha': {'domain': '12', 'command': 'ros2 launch alpha old:=true'},
    })
    calls = []

    def fake_stop(name):
        calls.append(('stop', name))
        return True, 'stopped'

    def fake_start(name, domain='', command=None):
        calls.append(('start', name, domain, command))
        return True, 'started'

    monkeypatch.setattr(web, 'stop_one', fake_stop)
    monkeypatch.setattr(web, 'start_one', fake_start)

    result = web.restart_all_programs('99', restore=True)

    assert result['count'] == 2
    assert result['stopped'] == ['alpha', 'beta']
    assert result['started'] == ['alpha', 'beta']
    assert result['restored'] == ['alpha']
    assert result['failed'] == []
    assert ('start', 'alpha', '12', 'ros2 launch alpha old:=true') in calls
    assert ('start', 'beta', '99', 'ros2 launch beta') in calls


def test_restart_all_without_restore_uses_current_inputs(monkeypatch):
    web = importlib.import_module('web_server')
    monkeypatch.setattr(web, 'BUTTONS', {'alpha': 'ros2 launch alpha'})
    monkeypatch.setattr(web, 'running_program_names', lambda: ['alpha'])
    monkeypatch.setattr(web, 'launch_specs_snapshot', lambda: {
        'alpha': {'domain': '12', 'command': 'ros2 launch alpha old:=true'},
    })
    starts = []

    def fake_start(name, domain='', command=None):
        starts.append((name, domain, command))
        return True, 'started'

    monkeypatch.setattr(web, 'stop_one', lambda name: (True, 'stopped'))
    monkeypatch.setattr(web, 'start_one', fake_start)

    result = web.restart_all_programs('99', restore=False)

    assert result['restored'] == []
    assert starts == [('alpha', '99', 'ros2 launch alpha')]


def test_restart_all_route_returns_result(monkeypatch):
    web = importlib.import_module('web_server')
    monkeypatch.setattr(web, 'restart_all_programs', lambda domain, restore: {
        'count': 1, 'stopped': ['alpha'], 'started': ['alpha'],
        'restored': ['alpha'] if restore else [], 'failed': [],
        'domain': domain,
    })
    client = web.app.test_client()
    response = client.post('/api/restart_all', json={'domain': '42', 'restore': True})
    assert response.status_code == 200
    assert response.get_json()['domain'] == '42'
    assert response.get_json()['restored'] == ['alpha']


def test_bulk_restart_uses_only_confirmed_processes(monkeypatch):
    web = importlib.import_module('web_server')
    monkeypatch.setattr(web, 'BUTTONS', dict.fromkeys(('driver', 'nav', 'logger', 'other'), 'run'))
    monkeypatch.setattr(web, 'launch_specs_snapshot', lambda: {
        'driver': {'domain': '12', 'command': 'run old'},
    })
    monkeypatch.setattr(web, 'program_identity', {
        'driver': [10, 1.0], 'nav': [20, 2.0], 'logger': [31, 4.0], 'other': [42, 5.0],
    }.get)
    calls = []
    monkeypatch.setattr(web, 'stop_one', lambda name: (calls.append(('stop', name)) or (True, 'stopped')))
    monkeypatch.setattr(web, 'start_one', lambda name, domain, command:
                        (calls.append(('start', name, domain, command)) or (True, 'started')))
    result = web.app.test_client().post('/api/programs/bulk', json={
        'action': 'restart', 'domain': '53', 'restore': True,
        'targets': [{'name': name, 'identity': identity} for name, identity in
                    [('nav', [20, 2.0]), ('driver', [10, 1.0]), ('logger', [30, 3.0])]],
    }).get_json()
    assert calls == [
        ('stop', 'nav'), ('stop', 'driver'),
        ('start', 'driver', '12', 'run old'), ('start', 'nav', '53', 'run'),
    ]
    assert result['started'] == ['driver', 'nav']
    assert [failure['name'] for failure in result['failed']] == ['logger']


def test_bulk_stop_rejects_unknown_or_duplicate_targets_and_skips_replaced_process(monkeypatch):
    web = importlib.import_module('web_server')
    monkeypatch.setattr(web, 'BUTTONS', {'nav': 'run', 'logger': 'record'})
    monkeypatch.setattr(web, 'program_identity', {'nav': [10, 2.0], 'logger': [20, 1.0]}.get)
    calls = []
    monkeypatch.setattr(web, 'stop_one', lambda name: (calls.append(name) or (True, 'stopped')))
    client = web.app.test_client()
    nav = {'name': 'nav', 'identity': [10, 1.0]}  # Same PID reused by another process.
    logger = {'name': 'logger', 'identity': [20, 1.0]}
    for targets in ([nav, nav], [logger, {'name': 'bad', 'identity': [16, 1.0]}]):
        assert client.post('/api/programs/bulk', json={'action': 'stop', 'targets': targets}).status_code == 400
    assert calls == []
    response = client.post('/api/programs/bulk', json={'action': 'stop', 'targets': [nav, logger]})
    assert response.status_code == 200
    assert response.get_json()['stopped'] == ['logger']
    assert [failure['name'] for failure in response.get_json()['failed']] == ['nav']
    assert calls == ['logger']
