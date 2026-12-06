import json
import os
import sys
from pathlib import Path
from types import SimpleNamespace

from flask import Flask
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from face_bridge import FaceBridge, FaceError, register_face


@pytest.fixture
def bridge(tmp_path, monkeypatch):
    desktop=tmp_path/'Desktop';desktop.mkdir()
    (desktop/'sirius_face.desktop').write_text(
        '[Desktop Entry]\nType=Application\nName=Sirius Face UI\n'
        'Exec=/robot/face/dist/robot.AppImage --no-sandbox\nStartupWMClass=sirius-face-2\n')
    instance=FaceBridge(tmp_path)
    monkeypatch.setattr(instance,'windows',lambda _:[])
    monkeypatch.setattr(instance,'launcher_windows',lambda:[])
    monkeypatch.setattr(instance,'processes',lambda _:[])
    monkeypatch.setattr(instance,'listening',lambda _:False)
    monkeypatch.setattr(instance,'place_window',lambda *_:None)
    return instance


def client(bridge, authenticated=True):
    app=Flask(__name__);app.config['TESTING']=True
    register_face(app,lambda:authenticated,bridge)
    return app.test_client()


def test_preview_requires_auth_and_never_captures_on_unauthorized_request(bridge, monkeypatch):
    monkeypatch.setattr(bridge,'preview',lambda:pytest.fail('must not capture'))
    assert client(bridge,False).get('/api/face/preview').status_code==401


def test_preview_returns_no_store_jpeg_and_handles_absent_window(bridge, monkeypatch):
    assert client(bridge).get('/api/face/preview').status_code==503
    monkeypatch.setattr(bridge,'preview',lambda:b'\xff\xd8example')
    response=client(bridge).get('/api/face/preview')
    assert response.status_code==200 and response.mimetype=='image/jpeg'
    assert response.headers['Cache-Control']=='no-store'


def test_subtitle_reads_current_face_process_only(bridge, tmp_path, monkeypatch):
    monkeypatch.setenv('XDG_RUNTIME_DIR', str(tmp_path))
    path = tmp_path/'sirius-face-subtitle.json'
    accessible = client(bridge)
    assert accessible.get('/api/face/subtitle').json == {'text': ''}
    path.write_text(json.dumps({'pid': os.getpid(), 'text': '少し待つのだ。'}))
    assert client(bridge, False).get('/api/face/subtitle').status_code == 401
    response = accessible.get('/api/face/subtitle')
    assert response.json == {'text': '少し待つのだ。'}
    assert response.headers['Cache-Control'] == 'no-store'
    path.write_text(json.dumps({'pid': 2**50, 'text': '古い字幕'}))
    assert accessible.get('/api/face/subtitle').json == {'text': ''}


def test_preview_scoped_window_cache_and_invalid_capture(bridge, monkeypatch):
    clock=[10.0]
    monkeypatch.setattr('face_bridge.time.monotonic',lambda:clock[0])
    monkeypatch.setattr(bridge,'windows',lambda _:[dict(id='0x123',width=1920,height=1080)])
    monkeypatch.setattr(bridge,'gui_env',lambda:{})
    calls=[]
    def run(args,**kwargs):
        calls.append(args);return SimpleNamespace(returncode=0,stdout=b'\xff\xd8image')
    monkeypatch.setattr('face_bridge.subprocess.run',run)
    assert bridge.preview()==bridge.preview()==b'\xff\xd8image'
    assert len(calls)==1 and calls[0][-1]=='0x123'
    clock[0]+=.25
    assert bridge.preview()==b'\xff\xd8image' and len(calls)==2
    bridge.preview_at=0
    monkeypatch.setattr('face_bridge.subprocess.run',lambda *a,**k:SimpleNamespace(returncode=1,stdout=b''))
    with pytest.raises(FaceError):bridge.preview()
    assert bridge.preview_cached is None


def test_auth_guards_read_and_control(bridge,monkeypatch):
    monkeypatch.setattr(bridge,'status',lambda:pytest.fail('Unauthenticated status read'))
    c=client(bridge,False)
    assert c.get('/api/face/status').status_code==401
    for action in ('launch', 'stop', 'restart'):
        assert c.post('/api/face/action',json={'action':action}).status_code==401


def test_status_is_read_only_cached_and_recovers_from_failure(bridge,monkeypatch):
    calls=[]
    monkeypatch.setattr(bridge,'listening',lambda _:True)
    monkeypatch.setattr(bridge,'rpc',lambda p:(calls.append(p) or dict(connected=True,expression='normal')))
    monkeypatch.setattr('face_bridge.subprocess.Popen',lambda *_a,**_k:pytest.fail('GET must never launch Face'))
    c=client(bridge)
    assert c.get('/api/face/status').json['connected']
    assert c.get('/api/face/status').json['expression']=='normal'
    assert calls==[{'action':'status'}]
    monkeypatch.setattr(bridge,'rpc',lambda _:(_ for _ in ()).throw(FaceError('offline')))
    assert not bridge.status(force=True)['connected']
    monkeypatch.setattr(bridge,'rpc',lambda _:dict(connected=True,expression='happy'))
    assert bridge.status(force=True)['connected']


def test_desktop_shortcut_is_used_and_repeated_launch_is_suppressed(bridge,monkeypatch):
    calls=[]
    monkeypatch.setattr(bridge,'gui_env',lambda:{'DISPLAY':':0'})
    monkeypatch.setattr('face_bridge.shutil.which',lambda name:'/usr/bin/'+name)
    def run(args, **kwargs):
        calls.append((args, kwargs))
        return SimpleNamespace(returncode=0)
    monkeypatch.setattr('face_bridge.subprocess.run', run)
    c=client(bridge)
    assert c.post('/api/face/action',json={'action':'launch'}).json['starting']
    assert c.post('/api/face/action',json={'action':'launch'}).json['already_running']
    assert len(calls)==1
    assert calls[0][0]==['gio','launch',str(bridge.home/'Desktop/sirius_face.desktop')]
    assert calls[0][1]['start_new_session']


def test_restart_closes_running_face_with_no_api_before_starting(bridge, monkeypatch):
    active = True
    calls = []
    monkeypatch.setattr(bridge, 'gui_env', lambda: {'DISPLAY': ':0'})
    monkeypatch.setattr(bridge, 'processes', lambda _: [123] if active else [])
    monkeypatch.setattr(bridge, 'windows', lambda _: [{'id': '0x11', 'pid': 123}] if active else [])

    def run(args, **kwargs):
        nonlocal active
        calls.append(args[0])
        if args[0] == 'wmctrl':
            assert args[1:] == ['-i', '-c', '0x11']
            active = False
        else:
            assert not active
        return SimpleNamespace(returncode=0)

    monkeypatch.setattr('face_bridge.subprocess.run', run)
    c = client(bridge)
    assert c.get('/api/face/status').json['running']
    assert c.post('/api/face/action', json={'action': 'restart'}).json['starting']
    assert calls == ['wmctrl', 'gio']


def test_restart_preserves_face_if_it_cannot_start(bridge, monkeypatch):
    monkeypatch.setattr(bridge, 'gui_env', lambda: {})
    monkeypatch.setattr(bridge, 'stop', lambda _: pytest.fail('Face must keep running'))
    assert client(bridge).post('/api/face/action', json={'action': 'restart'}).status_code == 503


@pytest.mark.parametrize('connected,running',[(True,False),(False,True)])
def test_existing_face_is_reused_without_launch(bridge,monkeypatch,connected,running):
    monkeypatch.setattr(bridge,'status',lambda:dict(connected=connected,running=running,starting=False))
    monkeypatch.setattr('face_bridge.subprocess.Popen',lambda *_a,**_k:pytest.fail('Duplicate Face launch'))
    assert bridge.action({'action':'launch'})['already_running']


@pytest.mark.parametrize('payload',[
    {'action':'arbitrary_rpc'}, {'action':'expression','expression':'not-an-expression'},
    {'action':'gaze','direction':'unbounded'}, {'action':'speak','text':'[nav]進め'},
    {'action':'speak','text':'[llm]質問'}, {'action':'subtitle','text':'x'*141},
    {'action':'speak','text':''}, {'action':'instruction','mode':'other','text':'進め'},
    {'action':'instruction','mode':'llm','text':'[nav]進め'},
    {'action':'instruction','mode':'nav','text':''}, {'action':'instruction','mode':'nav','text':'x'*201},
    ['launch'],
])
def test_invalid_values_and_navigation_tags_never_reach_face(bridge,monkeypatch,payload):
    monkeypatch.setattr(bridge,'rpc',lambda _:pytest.fail('Invalid payload sent to Face'))
    assert client(bridge).post('/api/face/action',json=payload).status_code==400


def test_allowed_commands_map_to_only_the_expected_face_rpc(bridge,monkeypatch):
    calls=[]
    monkeypatch.setattr(bridge,'status',lambda:dict(connected=True,running=True,starting=False,speech_ready=True))
    monkeypatch.setattr(bridge,'windows',lambda _:[dict(id='0x123',width=1920,height=1080)])
    monkeypatch.setattr(bridge,'rpc',lambda p:(calls.append(p) or {'ok':True}))
    c=client(bridge)
    for payload in [dict(action='expression',expression='happy'),dict(action='gaze',direction='up'),
                    dict(action='subtitle',text='テスト'),dict(action='speak',text='こんにちは'),
                    dict(action='instruction',mode='llm',text='前に進んで'),
                    dict(action='instruction',mode='nav',text='止まれ'),dict(action='clear_text')]:
        assert c.post('/api/face/action',json=payload).json['ok']
    assert calls==[dict(action='expression',expression='happy'),dict(action='gaze',x=960,y=162),
                   dict(action='subtitle',text='テスト'),dict(action='speak',text='こんにちは'),
                   dict(action='instruction',mode='llm',text='前に進んで'),
                   dict(action='instruction',mode='nav',text='止まれ'),dict(action='clear_text')]


def test_disconnected_face_does_not_accept_controls(bridge):
    c=client(bridge)
    assert c.get('/api/face/status').status_code==200
    assert c.post('/api/face/action',json=dict(action='expression',expression='normal')).status_code==503


def test_instruction_requires_the_speech_api(bridge, monkeypatch):
    monkeypatch.setattr(bridge,'status',lambda:dict(connected=True,running=True,starting=False,speech_ready=False))
    monkeypatch.setattr(bridge,'rpc',lambda _:pytest.fail('Instruction must not reach Face without speech API'))
    response=client(bridge).post('/api/face/action',json=dict(action='instruction',mode='llm',text='前に進んで'))
    assert response.status_code==503


@pytest.mark.parametrize('expression', ['battery', 'failure', 'hurt'])
def test_additional_display_modes_are_forwarded_to_face(bridge, monkeypatch, expression):
    calls=[]
    monkeypatch.setattr(bridge,'status',lambda:dict(connected=True,running=True,starting=False))
    monkeypatch.setattr(bridge,'rpc',lambda payload:(calls.append(payload) or {'ok':True}))
    response=client(bridge).post('/api/face/action',json=dict(action='expression',expression=expression))
    assert response.status_code==200 and response.json['ok']
    assert calls==[dict(action='expression',expression=expression)]


def test_worker_sends_typed_grpc_and_blocks_control_tags(monkeypatch):
    import face_worker
    calls=[]
    class Channel:
        def __enter__(self):return self
        def __exit__(self,*args):pass
    class Stub:
        def GetStatus(self,request,**kwargs):return SimpleNamespace(face_state='normal',eye_style='standard',mouth_style='standard')
        def SetExpression(self,request,**kwargs):calls.append(('expression',request.state,kwargs['timeout']))
        def Speak(self,request,**kwargs):calls.append(('speak',request.text,kwargs['timeout']))
    monkeypatch.setitem(sys.modules,'grpc',SimpleNamespace(insecure_channel=lambda _:Channel()))
    monkeypatch.setitem(sys.modules,'face_control_pb2',SimpleNamespace(ExpressionRequest=SimpleNamespace,SpeakRequest=SimpleNamespace))
    monkeypatch.setitem(sys.modules,'face_control_pb2_grpc',SimpleNamespace(FaceServiceStub=lambda _:Stub(),PythonControlServiceStub=lambda _:Stub()))
    assert face_worker.call('/face',dict(action='expression',expression='happy'))['ok']
    assert face_worker.call('/face',dict(action='speak',text='こんにちは'))['ok']
    with pytest.raises(ValueError):face_worker.call('/face',dict(action='speak',text='[nav]進め'))
    assert face_worker.call('/face',dict(action='instruction',mode='llm',text='前に進んで'))['ok']
    assert face_worker.call('/face',dict(action='instruction',mode='nav',text='止まれ'))['ok']
    assert calls==[('expression','happy',1.5),('speak','こんにちは',2.5),
                   ('speak','[llm]前に進んで',2.5),('speak','[nav]止まれ',2.5)]
    result=face_worker.call('/face',dict(action='status'))
    assert result['connected'] and result['speech_ready']
    assert calls[-1]==('speak','[ping]',.4)  # health probe produces no speech


def test_speech_presets_load_existing_data_and_persist_authenticated_crud(bridge, tmp_path, monkeypatch):
    import json

    path = tmp_path / '.config/sirius/face_speech_presets.json'
    monkeypatch.setattr(bridge, 'speech_presets_path', path)
    legacy = {'id': 'already-saved', 'text': '保存済みのセリフ'}
    path.parent.mkdir(parents=True)
    path.write_text(json.dumps({'version': 1, 'presets': [legacy]}, ensure_ascii=False))
    endpoint = '/api/face/speech-presets'
    unauthenticated = client(bridge, False)
    assert unauthenticated.get(endpoint).status_code == 401
    assert unauthenticated.post(endpoint, json={'text': '追加'}).status_code == 401

    authenticated = client(bridge)
    response = authenticated.get(endpoint)
    assert response.headers['Cache-Control'] == 'no-store'
    assert response.json['presets'] == [legacy]
    new = authenticated.post(endpoint, json={'text': '新しいセリフ'}).json['presets'][0]
    entry = f"{endpoint}/{new['id']}"
    assert authenticated.put(entry, json={'text': '更新したセリフ'}).status_code == 200
    reloaded = FaceBridge(tmp_path)
    monkeypatch.setattr(reloaded, 'speech_presets_path', path)
    assert client(reloaded).get(endpoint).json['presets'] == [dict(new, text='更新したセリフ'), legacy]
    assert client(reloaded).delete(entry).json['presets'] == [legacy]
    assert path.stat().st_mode & 0o777 == 0o600

def test_speech_settings_persist_and_are_auth_guarded(bridge):
    c=client(bridge)
    assert c.get('/api/face/speech-settings').json=={'enabled': True}
    response=c.patch('/api/face/speech-settings',json={'enabled': False})
    assert response.status_code==200 and response.json=={'enabled': False}
    assert c.get('/api/face/speech-settings').json=={'enabled': False}
    assert bridge.speech_settings_path.exists()
    assert client(bridge,False).get('/api/face/speech-settings').status_code==401
    assert client(bridge,False).patch('/api/face/speech-settings',json={'enabled': True}).status_code==401


def test_speech_settings_reject_non_boolean_value(bridge):
    response=client(bridge).patch('/api/face/speech-settings',json={'enabled': 'yes'})
    assert response.status_code==400

