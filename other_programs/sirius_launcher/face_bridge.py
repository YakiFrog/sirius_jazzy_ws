"""Launcher integration for the user's desktop SiriusFace shortcut."""
import configparser
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shlex
import shutil
import signal
import socket
import subprocess
import tempfile
import threading
import time
from uuid import uuid4

from flask import Blueprint, Response, jsonify, request
from fullscreen_workspace import ensure_fullscreen
from launcher_windows import launcher_windows
import automatic_speech
import speech_state

EXPRESSIONS = {'normal', 'happy', 'angry', 'sad', 'surprised', 'cat', 'wink', 'pien',
               'sleeping', 'battery', 'failure', 'hurt'}
SPEECH_LIMIT = 140
SPEECH_PRESET_LIMIT = 50
VOICE_DEFAULT_STYLE_ID = 54
VOICE_DEFAULTS = {'style_id': VOICE_DEFAULT_STYLE_ID, 'speed': 1.05,
                  'pitch': 0.0, 'intonation': 1.3, 'volume': 1.0}
VOICE_RANGES = {'speed': (0.5, 2.0), 'pitch': (-0.15, 0.15),
                'intonation': (0.0, 2.0), 'volume': (0.0, 2.0)}
GAZE = {'center': (.5, .5), 'left': (.15, .5), 'right': (.85, .5),
        'up': (.5, .15), 'down': (.5, .85)}


class FaceError(Exception):
    pass


class FaceBridge:
    def __init__(self, home=None):
        self.home = Path(home or Path.home())
        self.root = Path(os.environ.get('SIRIUS_FACE_HOME') or self.home/'sirius_face_anim2')
        self.lock = threading.RLock()
        self.cached = None
        self.cached_at = 0
        self.launch_until = 0
        self.cancel_placement = threading.Event()
        self.gui = None
        self.preview_lock = threading.Lock()
        self.preview_cached = None
        self.preview_at = 0

        self.speech_lock = threading.Lock()
        self.speech_audio_dir = self.home/'.config/sirius/face_speech_audio'
        self.speech_presets_path = Path(
            os.environ.get('SIRIUS_FACE_SPEECH_PRESETS')
            or self.home/'.config/sirius/face_speech_presets.json')
        self.speech_settings_path = Path(
            os.environ.get('SIRIUS_FACE_SPEECH_SETTINGS')
            or self.home/'.config/sirius/face_speech_settings.json')

    @staticmethod
    def normalize_voice(value=None):
        source = value if isinstance(value, dict) else {}
        voice = {}
        m = re.fullmatch(r'[+]?\d+', str(source.get('style_id', VOICE_DEFAULT_STYLE_ID)).strip())
        if m is None:
            raise ValueError('モデルを一覧から選んでください')
        style_id = int(m.group(0))
        if not 0 <= style_id <= 1000000:
            raise ValueError('モデルが不正です')
        voice['style_id'] = style_id
        for key, default in VOICE_DEFAULTS.items():
            if key == 'style_id':
                continue
            try:
                number = float(source.get(key, default))
            except (TypeError, ValueError):
                raise ValueError(f'{key}の音声設定が不正です')
            low, high = VOICE_RANGES[key]
            if not math.isfinite(number) or not low <= number <= high:
                raise ValueError(f'{key}は{low}〜{high}で指定してください')
            voice[key] = round(number, 3)
        return voice

    @staticmethod
    def speech_text(value):
        if not isinstance(value, str):
            raise ValueError('セリフを文字で入力してください')
        text = value.strip()
        if not text or len(text) > SPEECH_LIMIT:
            raise ValueError(f'セリフは1〜{SPEECH_LIMIT}文字で入力してください')
        if '[' in text or ']' in text:
            raise ValueError('読み上げセリフには制御タグを使えません')
        return text

    def _read_speech_presets(self):
        try:
            data = json.loads(self.speech_presets_path.read_text(encoding='utf-8'))
        except FileNotFoundError:
            return []
        except (OSError, ValueError) as error:
            raise FaceError('保存済みセリフプリセットを読み込めません') from error
        rows = data.get('presets') if isinstance(data, dict) else data
        if not isinstance(rows, list):
            raise FaceError('保存済みセリフプリセットの形式が不正です')
        presets, texts = [], set()
        for row in rows:
            if not isinstance(row, dict):
                continue
            try:
                text = self.speech_text(row.get('text'))
            except ValueError:
                continue
            if text in texts:
                continue
            preset_id = row.get('id')
            if not isinstance(preset_id, str) or not preset_id.strip():
                preset_id = uuid4().hex
            try:
                voice = self.normalize_voice(row.get('voice'))
            except ValueError:
                voice = dict(VOICE_DEFAULTS)
            presets.append({'id': preset_id, 'text': text, 'voice': voice})
            texts.add(text)
            if len(presets) >= SPEECH_PRESET_LIMIT:
                break
        return presets

    def _write_speech_presets(self, presets):
        path = self.speech_presets_path
        path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
        payload = json.dumps({'version': 2, 'presets': presets}, ensure_ascii=False, indent=2) + '\n'
        with tempfile.NamedTemporaryFile('w', encoding='utf-8', dir=path.parent,
                                         prefix='.face-speech-', delete=False) as stream:
            temporary = Path(stream.name)
            try:
                stream.write(payload)
                stream.flush()
                os.fsync(stream.fileno())
                os.replace(temporary, path)
            finally:
                temporary.unlink(missing_ok=True)
        try:
            os.chmod(path, 0o600)
        except OSError:
            pass

    def speech_presets(self):
        with self.speech_lock:
            return self._read_speech_presets()
    def speech_settings(self):
        try:
            data = json.loads(self.speech_settings_path.read_text(encoding='utf-8'))
        except (FileNotFoundError, OSError, ValueError):
            return {'enabled': True}
        return {'enabled': bool(data.get('enabled', True)) if isinstance(data, dict) else True}

    def update_speech_settings(self, data):
        if not isinstance(data, dict) or not isinstance(data.get('enabled'), bool):
            raise ValueError('音声通知の設定が不正です')
        path = self.speech_settings_path
        path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
        payload = json.dumps({'version': 1, 'enabled': data['enabled']},
                             ensure_ascii=False, indent=2) + '\n'
        with tempfile.NamedTemporaryFile('w', encoding='utf-8', dir=path.parent,
                                         prefix='.face-speech-settings-', delete=False) as stream:
            temporary = Path(stream.name)
            try:
                stream.write(payload)
                stream.flush()
                os.fsync(stream.fileno())
                os.replace(temporary, path)
            finally:
                temporary.unlink(missing_ok=True)
        try:
            os.chmod(path, 0o600)
        except OSError:
            pass
        with self.lock:
            self.cached = None
        return {'enabled': data['enabled']}


    def add_speech_preset(self, text, voice=None):
        text = self.speech_text(text)
        voice = self.normalize_voice(voice)
        with self.speech_lock:
            presets = self._read_speech_presets()
            if any(item['text'] == text for item in presets):
                return presets
            if len(presets) >= SPEECH_PRESET_LIMIT:
                raise ValueError(f'セリフプリセットは{SPEECH_PRESET_LIMIT}件までです')
            presets.insert(0, {'id': uuid4().hex, 'text': text, 'voice': voice})
            self._write_speech_presets(presets)
        try:
            self.preview_audio(text, voice)
        except (FaceError, OSError):
            pass
        return presets

    def update_speech_preset(self, preset_id, text, voice=None):
        if not isinstance(preset_id, str) or not preset_id:
            raise ValueError('編集するセリフプリセットを指定してください')
        text = self.speech_text(text)
        with self.speech_lock:
            presets = self._read_speech_presets()
            target = next((item for item in presets if item['id'] == preset_id), None)
            if target is None:
                raise FileNotFoundError('編集するセリフプリセットが見つかりません')
            if any(item['id'] != preset_id and item['text'] == text for item in presets):
                raise ValueError('同じセリフがすでに登録されています')
            normalized = self.normalize_voice(target.get('voice') if voice is None else voice)
            if target['text'] != text or target.get('voice') != normalized:
                target['text'] = text
                target['voice'] = normalized
                self._write_speech_presets(presets)
        try:
            self.preview_audio(text, normalized)
        except (FaceError, OSError):
            pass
        return presets

    def delete_speech_preset(self, preset_id):
        if not isinstance(preset_id, str) or not preset_id:
            raise ValueError('削除するセリフプリセットを指定してください')
        with self.speech_lock:
            presets = self._read_speech_presets()
            remaining = [item for item in presets if item['id'] != preset_id]
            if len(remaining) != len(presets):
                self._write_speech_presets(remaining)
            return remaining

    def preview(self):
        """A small, fresh snapshot of the actual Face window; never the desktop."""
        with self.preview_lock:
            if self.preview_cached is not None and time.monotonic()-self.preview_at < .08:
                return self.preview_cached
            self.preview_cached = None
            windows = self.windows(self.shortcut())
            if not windows:
                raise FaceError('SiriusFaceのウィンドウがありません')
            window = max(windows, key=lambda w:w['width']*w['height'])
            try:
                result = subprocess.run(['/usr/bin/python3',str(Path(__file__).with_name('face_preview_worker.py')),window['id']],
                    capture_output=True, timeout=2, env=self.gui_env())
            except (OSError, subprocess.TimeoutExpired) as error:
                raise FaceError('顔ウィンドウのキャプチャを取得できません') from error
            if result.returncode or not result.stdout.startswith(b'\xff\xd8') or len(result.stdout)>150000:
                raise FaceError('顔のキャプチャは未取得です（表示環境を確認してください）')
            self.preview_cached, self.preview_at = result.stdout, time.monotonic()
            return result.stdout

    def shortcut(self):
        explicit = os.environ.get('SIRIUS_FACE_SHORTCUT')
        paths = [Path(explicit)] if explicit else [
            self.home/'Desktop/sirius_face.desktop', self.home/'デスクトップ/sirius_face.desktop',
            self.home/'.local/share/applications/sirius_face.desktop']
        for path in paths:
            if not path.is_file():
                continue
            config = configparser.ConfigParser(interpolation=None)
            try:
                config.read(path)
            except (OSError, configparser.Error):
                continue
            if 'Desktop Entry' not in config:
                continue
            entry = config['Desktop Entry']
            try:
                args = shlex.split(entry.get('Exec', ''))
            except ValueError:
                continue
            if entry.get('Type') == 'Application' and args:
                return dict(path=path, executable=args[0], name=entry.get('Name', 'Sirius Face UI'),
                            wm_class=entry.get('StartupWMClass', 'sirius-face-2').lower())
        return None

    def gui_env(self):
        if self.gui is not None:
            return self.gui
        env = dict(os.environ)
        if not env.get('DISPLAY'):
            try:
                result = subprocess.run(['pgrep', '-u', str(os.getuid()), '-x', 'gnome-shell'],
                                        capture_output=True, text=True, timeout=.5)
                for pid in result.stdout.split():
                    for item in Path('/proc', pid, 'environ').read_bytes().split(b'\0'):
                        key, _, value = item.partition(b'=')
                        if key.decode() in {'DISPLAY', 'XAUTHORITY', 'XDG_RUNTIME_DIR',
                                            'DBUS_SESSION_BUS_ADDRESS', 'WAYLAND_DISPLAY'}:
                            env[key.decode()] = value.decode()
                    break
            except (OSError, subprocess.TimeoutExpired):
                pass
        self.gui = env
        return env

    def windows(self, shortcut):
        if not shortcut or not shutil.which('wmctrl'):
            return []
        try:
            result = subprocess.run(['wmctrl', '-lpGx'], env=self.gui_env(), capture_output=True,
                                    text=True, timeout=.6)
            windows = []
            for line in result.stdout.splitlines():
                fields = line.split(None, 9)
                if len(fields) >= 9 and shortcut['wm_class'] in fields[7].lower().split('.'):
                    windows.append(dict(id=fields[0], pid=int(fields[2]),
                                        width=int(fields[5]), height=int(fields[6])))
            return windows
        except (OSError, ValueError, subprocess.TimeoutExpired):
            return []

    def processes(self, shortcut):
        if not shortcut:
            return []
        command = shortcut['executable']
        executable = Path(command if os.path.isabs(command) else shutil.which(command) or '')
        if not executable.is_absolute():
            return []
        executable = executable.resolve()
        # An AppImage's UI runs from a temporary FUSE mount with a different
        # executable path. Match the mount type and the app's executable name.
        mount_type = 'fuse.' + executable.name
        mounts = {
            Path(fields[4].replace(r'\040', ' '))
            for line in Path('/proc/self/mountinfo').read_text().splitlines()
            if (fields := line.split()) and fields[fields.index('-') + 1] == mount_type
        } if executable.suffix.lower() == '.appimage' else set()
        result = subprocess.run(['ps', '-u', str(os.getuid()), '-o', 'pid='],
                                capture_output=True, text=True, timeout=1, check=True)
        found = []
        for pid in map(int, result.stdout.split()):
            try:
                target = Path(os.readlink(f'/proc/{pid}/exe'))
            except (FileNotFoundError, PermissionError, ProcessLookupError):
                continue
            if target == executable or (
                target.name.lower() == shortcut['wm_class'] and target.parent in mounts
            ):
                found.append(pid)
        return found

    def stop(self, shortcut):
        pids = self.processes(shortcut)
        windows = self.windows(shortcut)
        if not pids and (windows or time.monotonic() < self.launch_until):
            raise FaceError('顔のプロセスを確認できません。少し待ってから再試行してください')
        self.cancel_placement.set()
        self.cached = self.preview_cached = None
        self.launch_until = 0
        for window in windows:
            if window['pid'] in pids:
                try:
                    subprocess.run(['wmctrl', '-i', '-c', window['id']], env=self.gui_env(),
                                   capture_output=True, timeout=1)
                except (OSError, subprocess.TimeoutExpired):
                    break

        def wait_for_exit(timeout):
            deadline = time.monotonic() + timeout
            remaining = self.processes(shortcut)
            while remaining and time.monotonic() < deadline:
                time.sleep(.1)
                remaining = self.processes(shortcut)
            return remaining

        remaining = wait_for_exit(2 if windows else 0)
        for sig in (signal.SIGTERM, signal.SIGKILL):
            if not remaining:
                break
            for pid in remaining:
                try:
                    fd = os.pidfd_open(pid)
                except ProcessLookupError:
                    continue
                try:
                    if pid in self.processes(shortcut):
                        signal.pidfd_send_signal(fd, sig)
                except ProcessLookupError:
                    pass
                finally:
                    os.close(fd)
            remaining = wait_for_exit(2)
        if remaining or self.windows(shortcut) or self.listening(50051):
            raise FaceError('SiriusFaceの終了を確認できません')
        return dict(ok=True, stopped=True)

    def launch(self, shortcut, env):
        result = subprocess.run(['gio', 'launch', str(shortcut['path'])], env=env,
                                stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                                stderr=subprocess.DEVNULL, timeout=3, start_new_session=True)
        if result.returncode:
            raise FaceError('SiriusFaceのショートカットを起動できませんでした')
        self.launch_until = time.monotonic()+30
        self.cached = None
        if env.get('DISPLAY'):
            self.cancel_placement.set()
            self.cancel_placement = threading.Event()
            threading.Thread(target=self.place_window, args=(shortcut, env, self.cancel_placement),
                             daemon=True).start()
        return dict(ok=True, starting=True)

    def place_window(self, shortcut, env, canceled):
        # Follow the same workspace setting as desktop autostart.
        config_dir = Path(env.get('XDG_CONFIG_HOME') or self.home/'.config')
        config = configparser.ConfigParser(interpolation=None)
        try:
            config.read(config_dir/'autostart/sirius-face.desktop')
            args = shlex.split(config.get('Desktop Entry', 'Exec', fallback=''))
        except (OSError, ValueError, configparser.Error):
            args = []
        workspace = None
        for arg in args:
            key, _, value = arg.partition('=')
            if key == 'SIRIUS_FACE_WORKSPACE' and value.isdecimal():
                workspace = int(value)
                break
        deadline = time.monotonic()+30
        while not canceled.is_set() and time.monotonic() < deadline:
            windows = self.windows(shortcut)
            if windows:
                with self.lock:
                    if not canceled.is_set():
                        ensure_fullscreen(windows[0]['id'], workspace, env)
                return
            canceled.wait(.25)

    def launcher_windows(self):
        port = os.environ.get('SIRIUS_WEB_PORT', '8090')
        return launcher_windows(port, self.gui_env())

    def focus_screen(self, target):
        windows = self.windows(self.shortcut()) if target == 'face' else self.launcher_windows()
        label = '顔' if target == 'face' else 'Launcher'
        if not windows:
            raise FaceError(label+'のウィンドウが見つかりません')
        result = subprocess.run(['wmctrl', '-i', '-a', windows[0]['id']], env=self.gui_env(),
                                capture_output=True, timeout=1)
        if result.returncode:
            raise FaceError(label+'の画面を表示できませんでした')
        return dict(ok=True, screen=target)

    @staticmethod
    def listening(port):
        try:
            with socket.create_connection(('127.0.0.1', port), timeout=.15):
                return True
        except OSError:
            return False

    def rpc(self, payload):
        python = self.root/'venv/bin/python'
        if not python.exists() or not (self.root/'scripts/stubs/face_control_pb2_grpc.py').exists():
            raise FaceError('SiriusFaceの通信環境が見つかりません')
        try:
            env = {key: value for key, value in os.environ.items() if key not in {'PYTHONPATH', 'PYTHONHOME'}}
            wait_for_playback = payload.get('action') in {'speak', 'automatic_speak'}
            result = subprocess.run([str(python), str(Path(__file__).with_name('face_worker.py')), str(self.root)],
                                    input=json.dumps(payload), capture_output=True, text=True,
                                    timeout=30 if wait_for_playback else 4, env=env)
            data = json.loads(result.stdout.splitlines()[-1])
        except (OSError, ValueError, IndexError, subprocess.TimeoutExpired) as error:
            raise FaceError('SiriusFaceの応答を確認できません') from error
        if data.get('error'):
            raise FaceError(data['error'])
        return data

    def status(self, force=False):
        with self.lock:
            now = time.monotonic()
            if not force and self.cached is not None and now-self.cached_at < 2:
                return dict(self.cached)
            shortcut = self.shortcut()
            windows = self.windows(shortcut)
            pids = self.processes(shortcut)
            state = dict(connected=False, running=bool(pids or windows), window_visible=bool(windows),
                         starting=now < self.launch_until, shortcut_available=bool(shortcut),
                         shortcut_name=shortcut['name'] if shortcut else 'Sirius Face UI',
                         speech_ready=False, expression=None, error=None,
                         launcher_visible=bool(self.launcher_windows()),
                         switch_shortcuts=(self.home/'.config/autostart/sirius-screen-switch.desktop').is_file())
            if self.listening(50051):
                try:
                    state.update(self.rpc({'action': 'status'}))
                    state.update(running=True, starting=False)
                    self.launch_until = 0
                except FaceError as error:
                    state['error'] = str(error)
            state['speech_ready'] = state['connected'] and bool(state.get('speech_ready'))
            state['speech_enabled'] = self.speech_settings()['enabled']
            self.cached, self.cached_at = state, time.monotonic()
            return dict(state)

    @staticmethod
    def subtitle():
        runtime_dir = Path(os.environ.get('XDG_RUNTIME_DIR') or f'/run/user/{os.getuid()}')
        try:
            with (runtime_dir/'sirius-face-subtitle.json').open('rb') as stream:
                data = json.loads(stream.read(8192))
            if not isinstance(data, dict):
                return ''
            pid, text = data.get('pid'), data.get('text')
            if type(pid) is not int or pid <= 0 or not isinstance(text, str):
                return ''
            os.kill(pid, 0)
            return text[:1000]
        except (OSError, ValueError, OverflowError):
            return ''

    def voice_models(self):
        import urllib.error
        import urllib.request

        request = urllib.request.Request('http://127.0.0.1:50053/models', method='GET')
        try:
            with urllib.request.urlopen(request, timeout=10) as response:
                data = json.loads(response.read(1_000_000).decode('utf-8'))
        except (OSError, urllib.error.URLError, ValueError) as error:
            raise FaceError('音声モデル一覧を取得できません') from error
        rows = data.get('models') if isinstance(data, dict) else None
        if not isinstance(rows, list):
            raise FaceError('音声モデル一覧の形式が不正です')
        models = []
        for row in rows:
            if not isinstance(row, dict):
                continue
            style_id = row.get('style_id')
            speaker = row.get('speaker')
            style = row.get('style')
            if type(style_id) is not int or not 0 <= style_id <= 1000000:
                continue
            if not isinstance(speaker, str) or not isinstance(style, str):
                continue
            models.append({
                'style_id': style_id,
                'speaker': speaker[:80],
                'style': style[:80],
            })
            if len(models) >= 1000:
                break
        return models

    def preview_audio(self, text, voice=None):
        import urllib.error
        import urllib.request

        voice = self.normalize_voice(voice)
        cache_key = hashlib.sha256(json.dumps(
            {'text': text, 'voice': voice}, ensure_ascii=False, sort_keys=True).encode('utf-8')).hexdigest()
        cache_path = self.speech_audio_dir / f'{cache_key}.wav'
        if cache_path.is_file():
            try:
                return cache_path.read_bytes()
            except OSError:
                pass

        payload = json.dumps({'text': text, 'voice': voice}).encode('utf-8')
        request = urllib.request.Request(
            'http://127.0.0.1:50053/synthesize', data=payload,
            headers={'Content-Type': 'application/json'}, method='POST')
        try:
            with urllib.request.urlopen(request, timeout=30) as response:
                audio = response.read()
        except urllib.error.HTTPError as error:
            detail = error.read().decode('utf-8', errors='replace')[:300]
            raise FaceError(f'音声プレビューを生成できません: {detail}') from error
        except (OSError, urllib.error.URLError) as error:
            raise FaceError('音声プレビューサービスへ接続できません') from error
        if not audio:
            raise FaceError('音声プレビューが空です')
        self.speech_audio_dir.mkdir(parents=True, exist_ok=True, mode=0o700)
        with tempfile.NamedTemporaryFile('wb', dir=self.speech_audio_dir,
                                         prefix='.preview-', delete=False) as stream:
            temporary = Path(stream.name)
            try:
                stream.write(audio)
                stream.flush()
                os.fsync(stream.fileno())
                os.replace(temporary, cache_path)
            finally:
                temporary.unlink(missing_ok=True)
        return audio

    def action(self, data):
        if not isinstance(data, dict):
            raise ValueError('操作内容が不正です')
        action = data.get('action')
        if action not in {'launch', 'stop', 'restart', 'focus', 'focus_launcher', 'expression',
                          'gaze', 'subtitle', 'clear_text', 'speak', 'instruction'}:
            raise ValueError('対応していないFace操作です')
        payload = {'action': action}
        if action == 'expression':
            if data.get('expression') not in EXPRESSIONS:
                raise ValueError('表情を一覧から選んでください')
            payload['expression'] = data['expression']
        if action in {'subtitle', 'speak'}:
            text = data.get('text')
            if not isinstance(text, str) or not text.strip() or len(text.strip()) > 140:
                raise ValueError('表示・読み上げる文字を1〜140文字で入力してください')
            if action == 'speak' and ('[' in text or ']' in text):
                raise ValueError('読み上げには制御タグを使えません')
            payload['text'] = text.strip()
            if action == 'speak' and data.get('voice') is not None:
                payload['voice'] = self.normalize_voice(data.get('voice'))
            elif action == 'speak' and data.get('speed') is not None:
                try:
                    speed = float(data['speed'])
                except (TypeError, ValueError):
                    raise ValueError('読み上げ速度は0.5〜2.0で指定してください')
                if not math.isfinite(speed) or not 0.5 <= speed <= 2.0:
                    raise ValueError('読み上げ速度は0.5〜2.0で指定してください')
                payload['voice'] = dict(VOICE_DEFAULTS, speed=speed)
        if action == 'instruction':
            text = data.get('text')
            mode = data.get('mode')
            if mode not in {'llm', 'nav'}:
                raise ValueError('行動指示の方式を選んでください')
            if not isinstance(text, str) or not text.strip() or len(text.strip()) > 200:
                raise ValueError('行動指示を1〜200文字で入力してください')
            if '[' in text or ']' in text:
                raise ValueError('行動指示には制御タグを使えません')
            payload.update(mode=mode, text=text.strip())
        if action == 'gaze' and data.get('direction') not in GAZE:
            raise ValueError('視線の方向を選んでください')
        # Window switching must work even when Face's API is unavailable.
        if action in {'focus', 'focus_launcher'}:
            return self.focus_screen('face' if action == 'focus' else 'launcher')
        with self.lock:
            if action == 'launch':
                state = self.status()
                if state['connected'] or state['running'] or state['starting']:
                    return dict(ok=True, already_running=True)
            if action in {'launch', 'stop', 'restart'}:
                shortcut = self.shortcut()
                if not shortcut:
                    raise FaceError('デスクトップのSirius Face UIショートカットが見つかりません')
                if action == 'stop':
                    return self.stop(shortcut)
                env = self.gui_env()
                if not env.get('DISPLAY') and not env.get('WAYLAND_DISPLAY'):
                    raise FaceError('NUCのデスクトップに接続できません')
                if not shutil.which('gio'):
                    raise FaceError('SiriusFaceの起動に必要な gio が見つかりません')
                if action == 'restart':
                    self.stop(shortcut)
                return self.launch(shortcut, env)
            state = self.status()
            if not state['connected']:
                raise FaceError('SiriusFaceへ接続できません。顔の起動状態を確認してください')
            if action == 'instruction' and not state.get('speech_ready'):
                raise FaceError('SiriusFaceの指示APIへ接続できません。音声APIの状態を確認してください')
            if action == 'gaze':
                windows = self.windows(self.shortcut())
                if not windows:
                    raise FaceError('視線の基準となる顔ウィンドウが見つかりません')
                x, y = GAZE[data['direction']]
                payload.update(x=windows[0]['width']*x, y=windows[0]['height']*y)
            result = self.rpc(payload)
            self.cached = None
            return result


def register_face(app, auth_ok, bridge=None):
    bridge = bridge or FaceBridge()
    bp = Blueprint('face_control', __name__)

    @bp.get('/api/face/preview')
    def preview():
        if not auth_ok():
            return jsonify(error='auth'), 401
        try:
            response = Response(bridge.preview(), mimetype='image/jpeg')
            response.headers['Cache-Control'] = 'no-store'
            response.headers['X-Content-Type-Options'] = 'nosniff'
            return response
        except FaceError as error:
            return jsonify(error=str(error)), 503

    @bp.get('/api/face/status')
    def status():
        if not auth_ok():
            return jsonify(error='auth'), 401
        response = jsonify(bridge.status())
        response.headers['Cache-Control'] = 'no-store'
        return response

    @bp.get('/api/face/subtitle')
    def subtitle():
        if not auth_ok():
            return jsonify(error='auth'), 401
        response = jsonify(text=bridge.subtitle())
        response.headers['Cache-Control'] = 'no-store'
        return response

    @bp.post('/api/face/action')
    def action():
        if not auth_ok():
            return jsonify(error='auth'), 401
        try:
            return jsonify(bridge.action(request.get_json(silent=True)))
        except ValueError as error:
            return jsonify(error=str(error)), 400
        except (FaceError, OSError, subprocess.SubprocessError) as error:
            return jsonify(error=str(error)), 503

    @bp.post('/api/face/preview-audio')
    def preview_audio():
        if not auth_ok():
            return jsonify(error='auth'), 401
        data = request.get_json(silent=True)
        if not isinstance(data, dict):
            return jsonify(error='プレビュー内容が不正です'), 400
        text = data.get('text')
        try:
            if not isinstance(text, str) or not text.strip() or len(text.strip()) > 140:
                raise ValueError('プレビュー文字は1〜140文字で入力してください')
            if '[' in text or ']' in text:
                raise ValueError('プレビューには制御タグを使えません')
            voice = data.get('voice')
            if voice is None and data.get('speed') is not None:
                voice = dict(VOICE_DEFAULTS, speed=float(data['speed']))
            audio = bridge.preview_audio(text.strip(), voice)
        except ValueError as error:
            return jsonify(error=str(error)), 400
        except (FaceError, OSError) as error:
            return jsonify(error=str(error)), 503
        response = Response(audio, mimetype='audio/wav')
        response.headers['Cache-Control'] = 'no-store'
        return response

    @bp.get('/api/face/speech-now')
    def speech_now():
        if not auth_ok():
            return jsonify(error='auth'), 401
        response = jsonify(speech_state.snapshot())
        response.headers['Cache-Control'] = 'no-store'
        return response

    @bp.get('/api/face/speech-settings')
    def speech_settings():
        if not auth_ok():
            return jsonify(error='auth'), 401
        response = jsonify(bridge.speech_settings())
        response.headers['Cache-Control'] = 'no-store'
        return response

    @bp.patch('/api/face/speech-settings')
    def update_speech_settings():
        if not auth_ok():
            return jsonify(error='auth'), 401
        try:
            response = jsonify(bridge.update_speech_settings(request.get_json(silent=True)))
        except ValueError as error:
            return jsonify(error=str(error)), 400
        except (FaceError, OSError) as error:
            return jsonify(error=str(error)), 503
        response.headers['Cache-Control'] = 'no-store'
        return response

    @bp.route('/api/face/automatic-speech', methods=['GET', 'PATCH', 'POST'])
    def automatic_speech_settings():
        if not auth_ok():
            return jsonify(error='auth'), 401
        if request.method == 'GET':
            response = jsonify(lines=automatic_speech.lines_for_editor(),
                               expressions=automatic_speech.EXPRESSIONS)
            response.headers['Cache-Control'] = 'no-store'
            return response
        data = request.get_json(silent=True)
        if not isinstance(data, dict) or not isinstance(data.get('key'), str):
            return jsonify(error='発話条件を指定してください'), 400
        key = data['key']
        try:
            if request.method == 'PATCH':
                if 'text' not in data:
                    raise ValueError('セリフを入力してください')
                automatic_speech.save_line(key, data['text'], conditions=data.get('conditions'),
                                           reset_conditions=data.get('reset_conditions') is True)
                return jsonify(automatic_speech.line_for_editor(key))
            if data.get('preview') is True:
                text = automatic_speech.validate_template(key, data.get('text'))
                text = automatic_speech.render_line(key, preview=text)
            elif key in {'planner_fault', 'navigation_fault'}:
                # Older open tabs may still report navigation faults. The
                # server-side monitor owns these automatic announcements.
                return jsonify(ok=True, skipped=True)
            else:
                raise ValueError('発話条件を一覧から選んでください')
            return jsonify(bridge.rpc({'action': 'automatic_speak', 'text': text}))
        except ValueError as error:
            return jsonify(error=str(error)), 400
        except (FaceError, OSError) as error:
            return jsonify(error=str(error)), 503

    @bp.get('/api/face/voice-models')
    def voice_models():
        if not auth_ok():
            return jsonify(error='auth'), 401
        try:
            response = jsonify(models=bridge.voice_models())
        except (FaceError, OSError) as error:
            return jsonify(error=str(error)), 503
        response.headers['Cache-Control'] = 'no-store'
        return response

    @bp.get('/api/face/speech-presets')
    def speech_presets():
        if not auth_ok():
            return jsonify(error='auth'), 401
        try:
            response = jsonify(presets=bridge.speech_presets())
        except (FaceError, OSError) as error:
            return jsonify(error=str(error)), 503
        response.headers['Cache-Control'] = 'no-store'
        return response

    @bp.post('/api/face/speech-presets')
    def add_speech_preset():
        if not auth_ok():
            return jsonify(error='auth'), 401
        body = request.get_json(silent=True)
        if not isinstance(body, dict):
            return jsonify(error='セリフを入力してください'), 400
        try:
            response = jsonify(presets=bridge.add_speech_preset(body.get('text'), body.get('voice')))
        except ValueError as error:
            return jsonify(error=str(error)), 400
        except (FaceError, OSError) as error:
            return jsonify(error=str(error)), 503
        response.headers['Cache-Control'] = 'no-store'
        return response, 201

    @bp.route('/api/face/speech-presets/<preset_id>', methods=['PUT', 'PATCH'])
    def update_speech_preset(preset_id):
        if not auth_ok():
            return jsonify(error='auth'), 401
        body = request.get_json(silent=True)
        if not isinstance(body, dict):
            return jsonify(error='セリフを入力してください'), 400
        try:
            response = jsonify(presets=bridge.update_speech_preset(preset_id, body.get('text'), body.get('voice')))
        except ValueError as error:
            return jsonify(error=str(error)), 400
        except FileNotFoundError as error:
            return jsonify(error=str(error)), 404
        except (FaceError, OSError) as error:
            return jsonify(error=str(error)), 503
        response.headers['Cache-Control'] = 'no-store'
        return response

    @bp.delete('/api/face/speech-presets/<preset_id>')
    def delete_speech_preset(preset_id):
        if not auth_ok():
            return jsonify(error='auth'), 401
        try:
            response = jsonify(presets=bridge.delete_speech_preset(preset_id))
        except ValueError as error:
            return jsonify(error=str(error)), 400
        except (FaceError, OSError) as error:
            return jsonify(error=str(error)), 503
        response.headers['Cache-Control'] = 'no-store'
        return response

    app.register_blueprint(bp)
