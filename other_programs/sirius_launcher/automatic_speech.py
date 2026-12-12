"""User-editable SiriusFace lines for automatic navigation announcements."""
import json
import math
import os
from pathlib import Path
import re
import tempfile
import threading

EXPRESSIONS = ('normal', 'happy', 'angry', 'sad', 'surprised', 'cat', 'wink', 'pien', 'sleeping', 'failure')
TAG = re.compile(r'\[([^\[\]]+)\]')
VARIABLE = re.compile(r'\{([a-z_]+)\}')
WRITE_LOCK = threading.Lock()

VOICE_DEFAULT_STYLE_ID = 54
VOICE_DEFAULTS = {'style_id': VOICE_DEFAULT_STYLE_ID, 'speed': 1.05,
                  'pitch': 0.0, 'intonation': 1.3, 'volume': 1.0}
VOICE_RANGES = {'speed': (0.5, 2.0), 'pitch': (-0.15, 0.15),
                'intonation': (0.0, 2.0), 'volume': (0.0, 2.0)}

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

def with_voice(text, voice):
    if voice is None:
        return text
    settings = normalize_voice(voice)
    fields = [f"style_id={settings.pop('style_id')}"]
    fields.extend(f'{key}={value:.2f}' for key, value in settings.items())
    return '[voice:' + ','.join(fields) + ']' + text


def voice_for_line(key, saved=None):
    saved = read_settings() if saved is None else saved
    table = saved.get('_voices')
    voice = table.get(key) if isinstance(table, dict) else None
    if not isinstance(voice, dict):
        return None
    try:
        return normalize_voice(voice)
    except ValueError:
        return None


LINES = {
    'mppi_blocked': ('障害物で進めない', '[sad]{direction}に障害物があって進めないのだ。'),
    'mppi_approach': ('障害物に近づいてよける', '[normal]{direction}に障害物があるのだ。よけて進むのだ。'),
    'mppi_tight': ('少し前が通りにくい', '[normal]{direction}が少し通りにくいのだ。気をつけて進むのだ。'),
    'mppi_sudden_stop': ('障害物で急停止', '[surprised]{direction}に障害物があるのだ。急ブレーキしたのだ。'),
    'mppi_sideways': ('横向きの回避軌道', '[normal]{direction}へ少しよけるのだ。'),
    'pos_turn': ('ウインカーhazard・旋回', '[normal]旋回するのだ。'),
    'mppi_please_move': ('長時間停止・周りをあけてほしい', '[pien]周りをあけてほしいのだ。'),
    'mppi_detour': ('障害物を大きくよける', '障害物をよけて進むのだ。'),
    'nav_backup': ('復旧で後退する', '進み直すため、少し後退するのだ。'),
    'estop_electronic_on': ('電子非常停止 ON', '[surprised]電子非常停止がONになったのだ。'),
    'estop_electronic_off': ('電子非常停止 OFF', '[happy]電子非常停止を解除したのだ。'),
    'estop_physical_on': ('物理非常停止 ON', '[surprised]物理非常停止が押されたのだ。'),
    'estop_physical_off': ('物理非常停止 OFF', '[happy]物理非常停止が解除されたのだ。'),
    'waitpath_wait': ('待機優先・障害物で停止', 'ごめんなさい。障害物があって進めないのだ。'),
    'waitpath_turn': ('待機優先・旋回を確認', '障害物を避けるため、少し旋回するのだ。'),
    'planner_fault': ('経路生成の失敗・タイムアウト', '経路の生成に失敗したのだ。周囲と地図を確認するのだ。'),
    'navigation_fault': ('経路追従などの失敗・タイムアウト', '走行に失敗したのだ。状態を確認してほしいのだ。'),
    'mode_changed': ('走行モードを変更', '{mode}モード、秒速{speed}メートルに変更しました'),
    'tracking_waiting': ('対象追従・対象を探索中', '追従する人を探しているのだ。僕の正面に立ってほしいのだ。'),
    'tracking_locked': ('対象追従・ロックオン', '[happy]追従する人をロックオンしたのだ。ついていくのだ。'),
    'tracking_lost': ('対象追従・見失い', '[sad]追従する人を見失ったのだ。いったん止まるのだ。'),
    'tracking_recovered': ('対象追従・再発見', '[happy]追従する人を見つけ直したのだ。またついていくのだ。'),
    'tracking_soft_far': ('対象追従・距離の注意', 'あんまり僕から離れないでね、追いかけるのちょっと大変なのだ。'),
    'tracking_far': ('対象追従・見失いの警告', '[surprised]{distance}それ以上離れたら見失うかもしれないのだ。'),
}
EXAMPLES = {
    'mppi_blocked': {'direction': '周囲'},
    'mppi_approach': {'direction': '周囲'},
    'mppi_tight': {'direction': '前方'},
    'mppi_sudden_stop': {'direction': '前方'},
    'mppi_sideways': {'direction': '右側'},
    'mode_changed': {'mode': '通常', 'speed': '0.9'},
    'tracking_far': {'distance': 'いま約8.0メートル離れているのだ。'},
}


CONDITIONS = {
    'mppi_blocked': {'hold': ('停止が続く時間', '秒', 1.5, 0.5, 5.0)},
    'mppi_approach': {
        'hold': ('移動中の継続時間', '秒', 0.4, 0.1, 2.0),
        'min_move': ('実際の移動量', 'm', 0.03, 0.01, 0.2),
    },
    'mppi_tight': {
        'clearance': ('前方の距離', 'm', 1.0, 0.3, 2.0),
        'hold': ('狭所の継続時間', '秒', 0.6, 0.2, 2.0),
        'min_move': ('実際の移動量', 'm', 0.03, 0.01, 0.2),
    },
    'mppi_sudden_stop': {
        'drop_speed': ('直前の速度', 'm/s', 0.15, 0.05, 1.0),
        'stop_speed': ('停止判定速度', 'm/s', 0.03, 0.0, 0.2),
        'window': ('検出時間', '秒', 0.8, 0.2, 2.0),
    },
    'mppi_please_move': {
        'wait': ('停止が続く時間', '秒', 10.0, 3.0, 60.0),
        'repeat': ('再発話間隔', '秒', 20.0, 10.0, 120.0),
        'clearance': ('周囲の距離', 'm', 0.7, 0.2, 1.5),
    },
    'mppi_sideways': {
        'angle_min': ('横方向の最小角度', '度', 50.0, 30.0, 90.0),
        'angle_max': ('横方向の最大角度', '度', 130.0, 90.0, 170.0),
        'hold': ('継続時間', '秒', 0.4, 0.1, 2.0),
    },
    'pos_turn': {
        'hold': ('旋回の継続時間', '秒', 0.4, 0.1, 2.0),
    },
    'mppi_detour': {
        'planned': ('回避軌道の横ずれ', 'm', 0.4, 0.2, 1.0),
        'actual': ('車体の横ずれ', 'm', 0.2, 0.1, 0.8),
    },
}
CONDITION_HELP = {
    'mppi_blocked': '安全監視が障害物に反応し、指令の出力と車体の動きが止まったとき。',
    'mppi_approach': '衝突監視APPROACH中に、odom位置が実際に動いているとき。',
    'mppi_tight': '衝突監視未作動でも前方が近く、odom位置が実際に動いているとき。',
    'mppi_sudden_stop': '障害物検知中に、odom速度が短時間で大きく低下したとき。',
    'mppi_sideways': 'MPPIの最適軌道が前方から横方向へ大きく曲がり、posのウインカーがleft/rightのとき。',
    'pos_turn': 'posのウインカー指令がhazardで、旋回指令が出ているとき。',
    'mppi_please_move': '障害物や周囲の接近で実移動が止まり、その状態が長時間続いているとき。',
    'mppi_detour': '元の経路に障害物があり、MPPIの回避軌道と車体が同じ側にずれたとき。',
    'nav_backup': 'Nav2の復旧動作 BackUp 中に、後退指令とオドメトリで後退を確認したとき。',
}


def condition_values(key, saved=None):
    saved = read_settings() if saved is None else saved
    table = saved.get('_conditions')
    custom = table.get(key) if isinstance(table, dict) else None
    return {name: custom[name] if isinstance(custom, dict) and valid_condition(custom.get(name), low, high)
            else default for name, (_, _, default, low, high) in CONDITIONS.get(key, {}).items()}


def valid_condition(value, low, high):
    return type(value) in (int, float) and low <= value <= high and math.isfinite(value)


def settings_path():
    return Path(os.getenv('SIRIUS_AUTOMATIC_SPEECH') or
                Path.home() / '.config/sirius/automatic_speech.json')


def validate_text(text):
    if not isinstance(text, str) or not text.strip() or len(text.strip()) > 140:
        raise ValueError('読み上げる文を1〜140文字で入力してください')
    text = text.strip()
    plain = TAG.sub('', text)
    if any(tag not in EXPRESSIONS for tag in TAG.findall(text)) or '[' in plain or ']' in plain:
        raise ValueError('一覧にある表情タグだけ使用できます')
    if not plain.strip():
        raise ValueError('表情タグのほかに読み上げる文を入れてください')
    return text


def validate_template(key, text):
    text = validate_text(text)
    if set(VARIABLE.findall(text)) - EXAMPLES.get(key, {}).keys():
        raise ValueError('この発話条件では使用できない置き換え項目があります')
    return text


def read_settings():
    try:
        data = json.loads(settings_path().read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def line_enabled(key, saved=None):
    saved = read_settings() if saved is None else saved
    disabled = saved.get('_disabled')
    return not (isinstance(disabled, list) and key in disabled)


def line_for_editor(key, saved=None):
    saved = read_settings() if saved is None else saved
    label, default = LINES[key]
    conditions = condition_values(key, saved)
    return {'key': key, 'label': label, 'text': saved.get(key, default),
            'enabled': line_enabled(key, saved),
            'voice': voice_for_line(key, saved),
            'default': default, 'variables': list(EXAMPLES.get(key, {})),
            'condition_help': CONDITION_HELP.get(key, ''),
            'conditions': [{'name': name, 'label': title, 'unit': unit, 'value': conditions[name],
                            'min': low, 'max': high}
                           for name, (title, unit, _, low, high) in CONDITIONS.get(key, {}).items()]}


def lines_for_editor():
    saved = read_settings()
    return [line_for_editor(key, saved) for key in LINES]


def save_line(key, text, *, conditions=None, reset_conditions=False, enabled=None, voice=None, reset_voice=False):
    if key not in LINES:
        raise ValueError('発話条件を一覧から選んでください')
    if enabled is not None and not isinstance(enabled, bool):
        raise ValueError('読み上げのオン・オフを指定してください')
    if text is not None:
        render_line(key, preview=text)
        text = text.strip()
    if voice is not None:
        if not isinstance(voice, dict):
            raise ValueError('音声設定が不正です')
        voice = normalize_voice(voice)
    fields = CONDITIONS.get(key, {})
    if conditions is not None:
        if (not isinstance(conditions, dict) or conditions.keys() != fields.keys()
                or any(not valid_condition(conditions[name], low, high)
                       for name, (_, _, _, low, high) in fields.items())):
            raise ValueError('発話条件を表示された範囲で入力してください')
        if key == 'mppi_detour' and conditions['actual'] > conditions['planned']:
            raise ValueError('車体の横ずれは回避軌道の横ずれ以下にしてください')
    with WRITE_LOCK:
        path = settings_path()
        saved = read_settings()
        if text is not None:
            saved[key] = text
        elif enabled is None:
            saved.pop(key, None)
        if enabled is not None:
            disabled = saved.get('_disabled')
            disabled = [item for item in disabled if isinstance(item, str)] if isinstance(disabled, list) else []
            if enabled:
                disabled = [item for item in disabled if item != key]
            elif key not in disabled:
                disabled.append(key)
            if disabled:
                saved['_disabled'] = disabled
            else:
                saved.pop('_disabled', None)
        if fields and (conditions is not None or reset_conditions):
            table = saved.get('_conditions')
            table = table if isinstance(table, dict) else {}
            if reset_conditions:
                table.pop(key, None)
            else:
                table[key] = conditions
            saved['_conditions'] = table
        if voice is not None or reset_voice:
            existing = saved.get('_voices')
            voices = existing if isinstance(existing, dict) else {}
            if reset_voice:
                voices.pop(key, None)
            else:
                voices[key] = voice
            if voices:
                saved['_voices'] = voices
            else:
                saved.pop('_voices', None)
        path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
        with tempfile.NamedTemporaryFile('w', encoding='utf-8', dir=path.parent,
                                         prefix='.automatic-speech-', delete=False) as stream:
            temporary = Path(stream.name)
            try:
                json.dump(saved, stream, ensure_ascii=False, indent=2)
                stream.flush()
                os.replace(temporary, path)
            finally:
                temporary.unlink(missing_ok=True)
        return saved.get(key, LINES[key][1])


def render_line(key, *, preview=None, **variables):
    if key not in LINES:
        raise ValueError('発話条件を一覧から選んでください')
    default = LINES[key][1]
    values = {**EXAMPLES.get(key, {}), **variables}
    try:
        text = validate_template(key, preview if preview is not None else read_settings().get(key, default))
        return validate_text(VARIABLE.sub(lambda match: values[match[1]], text))
    except ValueError:
        if preview is not None:
            raise
        return validate_text(VARIABLE.sub(lambda match: values.get(match[1], ''), default))
