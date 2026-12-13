"""発話 (テキスト) を LLM で解釈して、ロボットへの指令にする。

WebSocket で {"type": "utterance", "text": "赤い箱を左のトレーに置いて"} が来ると、main.py が
CommandInterpreter.interpret() に「発話」「いま見えている箱」「置き場所」「直前までのやりとり」を渡す。
返り値の Command を main.py が実行する。

  action = 'pick'     object_id の箱を取る。place_id があればそこへ置く
           'release'  いま持っている箱をその場で離す
           'clarify'  あいまいなので聞き返す (reply が質問文)。ロボットは動かさない
           'none'     ロボットへの指令ではない / 解釈に失敗した (reply に理由)

実装は 2 つ。
  ClaudeInterpreter   Claude API (anthropic SDK)。API キーは環境変数 ANTHROPIC_API_KEY
  KeywordInterpreter  LLM なしの仮実装 (箱の id が発話に含まれるかだけを見る)

環境変数:
  LLM               auto (既定: キーと SDK があれば claude、無ければ keyword) | claude | keyword
  ANTHROPIC_API_KEY Claude API のキー
  LLM_MODEL         既定 claude-fable-5-2
  LLM_EFFORT        low (既定) | medium | high ...  考える深さ。低いほど速い
  LLM_TIMEOUT       1 回の呼び出しの上限 [s] (既定 30)
  LLM_FALLBACK      1 (既定) で、モデルが安全上の理由で断ったとき別モデルに自動で回す (ベータ機能)。0 で切る
  LLM_EXTRA_PROMPT  プロンプトに足す文 (例: 「ユーザーはロボットの正面に向かい合って立っている」)
  LLM_EXTRA_PROMPT_FILE  同じ内容をファイルで渡すとき
"""
from __future__ import annotations

import json
import logging
import os
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

log = logging.getLogger('uvicorn.error')

ACTIONS = ('pick', 'release', 'clarify', 'none')
HISTORY_MAX_TURNS = 6   # 聞き返しの文脈として LLM に渡す直近のやりとりの数


@dataclass
class Command:
    action: str                       # ACTIONS のどれか
    object_id: Optional[str] = None   # 対象の箱 (scene の id)
    place_id: Optional[str] = None    # 置き場所の id (place_targets の id。無ければ Pick だけ)
    reply: str = ''                   # ユーザーに返す文 (clarify のときは質問)
    meta: dict = field(default_factory=dict)   # デバッグ用 (model, elapsed_ms など)


class CommandInterpreter:
    name = 'none'

    async def interpret(self, text: str, scene: dict, place_targets: list,
                        history: Optional[list] = None) -> Command:
        """history: 同じ相手との直近のやりとり [{"text": 発話, "action", "object_id", "place_id", "reply"}]"""
        raise NotImplementedError


class KeywordInterpreter(CommandInterpreter):
    """LLM の代わりの仮実装。発話に箱の id (または id の '_' 以降) が含まれていれば pick にする。"""

    name = 'keyword (LLM 未接続)'

    async def interpret(self, text: str, scene: dict, place_targets: list,
                        history: Optional[list] = None) -> Command:
        lowered = text.lower()
        place_id = next((str(t['id']) for t in place_targets
                         if str(t['id']).lower() in lowered
                         or (t.get('label') and str(t['label']).lower() in lowered)), None)
        for obj in scene.get('objects', []):
            oid = obj['id']
            keys = {oid.lower(), oid.lower().split('_')[-1]}
            if any(k and k in lowered for k in keys):
                reply = f'{oid} を取って {place_id} に置きます' if place_id else f'{oid} を取ります'
                return Command('pick', object_id=oid, place_id=place_id, reply=reply)
        return Command('none', reply='対象の箱が分かりませんでした (LLM は未接続。箱の id を含めてください)')


# ---- Claude ---------------------------------------------------------------------------------

SYSTEM_PROMPT = """\
あなたは卓上のロボットアーム (xArm7) の音声インターフェースです。ユーザーは MR ヘッドセットを着けて \
机の前におり、机の上の箱をロボットに運ばせます。ユーザーの発話 (音声認識の結果なので、誤変換や \
言いよどみが混ざることがあります) を読み、ロボットへの指令を 1 つ決めてください。

毎回、次の情報が渡されます。
- objects: いま机の上に見えている箱。id、あれば label (人が付けた呼び名)、位置、大きさ。
- place_targets: 箱を置ける場所 (事前に決めてあるゾーン)。id、label (例:「ゾーン A」)、位置。
- history: このユーザーとの直前までのやりとり (古い順)。あなたが聞き返した直後の発話は、その質問への \
答えであることが多いので、合わせて解釈してください。
- utterance: 今回の発話。

位置と大きさはロボットの台座 (link_base) を原点とするメートル単位で、x がロボットから見て前、\
y がロボットから見て左、z が上です。「左」「右」「手前」「奥」がユーザーから見た向きなのか \
ロボットから見た向きなのかは、補足情報に立ち位置が書かれていればそれに従い、書かれておらず \
どちらの解釈かで選ぶ箱や置き場所が変わるなら聞き返してください。

決め方:
- pick: 運ぶ箱が 1 つに決まるとき。object_id に objects の id をそのまま入れます。置き場所も \
言われていて 1 つに決まるなら place_id に place_targets の id を入れ、置き場所に触れていなければ \
place_id は null (取るだけ) にします。箱は「赤色のボックス」「赤いの」のように色や label の一部で、\
置き場所は「A」「A のところ」のように label や id の一部だけで呼ばれることがよくあります。\
該当するものが 1 つだけなら、それを選んでください。
- release: いま持っている箱をその場で離してほしい、という発話のとき。
- clarify: 箱か置き場所の候補が複数あって決められない、言われた箱や場所が一覧に無い、聞き取りが \
崩れていて意図が読めない、というとき。ロボットは実際に物を動かすので、推測で動かすより聞き返す \
ほうが安全です。一方で、候補が実質 1 つしかないのに念のため確認する必要はありません。
- none: 雑談や独り言など、ロボットへの指令ではないとき。

id は必ず一覧にあるものを一字一句そのまま使い、一覧に無い id を作らないでください。箱や置き場所が \
決まらない項目は null にします (clarify で箱だけ分かっている場合は、分かった object_id を入れて構いません)。

reply はヘッドセットでユーザーに見せる (読み上げることもある) 日本語の短い 1 文です。pick と release では \
これからすることを、clarify では候補を具体的に挙げた質問を、none では指令として受け取らなかった \
ことを書きます。ユーザーは id を知らないので、label があれば label で、無ければ位置や大きさなど \
ユーザーに分かる言い方で箱と場所を呼んでください。
"""

OUTPUT_SCHEMA = {
    'type': 'object',
    'properties': {
        'action': {'type': 'string', 'enum': list(ACTIONS)},
        'object_id': {'anyOf': [{'type': 'string'}, {'type': 'null'}]},
        'place_id': {'anyOf': [{'type': 'string'}, {'type': 'null'}]},
        'reply': {'type': 'string'},
    },
    'required': ['action', 'object_id', 'place_id', 'reply'],
    'additionalProperties': False,
}

FALLBACK_BETA = 'server-side-fallback-2026-07-01'


def _round(values, digits=3):
    return [round(float(v), digits) for v in values]


def build_context(text: str, scene: dict, place_targets: list, history: Optional[list]) -> str:
    """LLM に渡すユーザーメッセージ (JSON) を作る。"""
    objects = []
    for o in scene.get('objects', []):
        item = {'id': o['id']}
        for key in ('label', 'color', 'description'):   # Unity 側が付けていれば渡す
            if o.get(key):
                item[key] = o[key]
        item['position_xyz'] = _round(o.get('position', []))
        item['size_xyz'] = _round(o.get('size', []))
        objects.append(item)
    targets = []
    for t in place_targets:
        item = {'id': str(t['id'])}
        if t.get('label'):
            item['label'] = t['label']
        if t.get('position'):
            item['position_xyz'] = _round(t['position'])
        targets.append(item)
    turns = [{'utterance': h.get('text', ''),
              'your_answer': {k: h.get(k) for k in ('action', 'object_id', 'place_id', 'reply')}}
             for h in (history or [])[-HISTORY_MAX_TURNS:]]
    return json.dumps({'objects': objects, 'place_targets': targets, 'history': turns,
                       'utterance': text}, ensure_ascii=False, indent=1)


def validate(data: dict, scene: dict, place_targets: list) -> Command:
    """LLM の出力を、いまの箱と置き場所の一覧に照らして Command にする。"""
    action = data.get('action')
    object_id = data.get('object_id') or None
    place_id = data.get('place_id') or None
    reply = str(data.get('reply') or '')
    if action not in ACTIONS:
        return Command('none', reply=f'LLM の応答が想定外でした (action={action!r})')
    object_ids = {o['id'] for o in scene.get('objects', [])}
    place_ids = {str(t['id']) for t in place_targets}
    if action == 'pick':
        # 一覧に無い id で動かさない (LLM の呼び出し中に箱が消えた場合もここに来る)
        if object_id not in object_ids:
            return Command('clarify', reply='どの箱か分かりませんでした。もう一度お願いします。')
        if place_id and place_id not in place_ids:
            return Command('clarify', object_id=object_id,
                           reply='置き場所が分かりませんでした。どこに置きますか？')
        return Command('pick', object_id=object_id, place_id=place_id, reply=reply)
    if action == 'clarify':
        return Command('clarify', object_id=object_id if object_id in object_ids else None,
                       place_id=place_id if place_id in place_ids else None, reply=reply)
    return Command(action, reply=reply)


class ClaudeInterpreter(CommandInterpreter):
    def __init__(self, client=None):
        import anthropic
        self._anthropic = anthropic
        self.model = os.environ.get('LLM_MODEL', 'claude-fable-5-2')
        self.effort = os.environ.get('LLM_EFFORT', 'low')
        self.use_fallback = os.environ.get('LLM_FALLBACK', '1') not in ('0', 'false', 'off')
        timeout = float(os.environ.get('LLM_TIMEOUT', '30'))
        self.client = client or anthropic.AsyncAnthropic(timeout=timeout, max_retries=1)
        self.system = SYSTEM_PROMPT + self._extra_prompt()
        self.name = f'claude ({self.model}, effort={self.effort})'

    @staticmethod
    def _extra_prompt() -> str:
        extra = os.environ.get('LLM_EXTRA_PROMPT', '').strip()
        path = os.environ.get('LLM_EXTRA_PROMPT_FILE', '').strip()
        if path:
            try:
                extra = (extra + '\n' + Path(path).read_text(encoding='utf-8')).strip()
            except OSError as e:
                log.warning('LLM_EXTRA_PROMPT_FILE を読めない: %s', e)
        return f'\n補足情報:\n{extra}\n' if extra else ''

    async def _call(self, content: str):
        kwargs = dict(
            model=self.model,
            max_tokens=4000,   # 考える分も含む。出力は短い JSON だけ
            system=[{'type': 'text', 'text': self.system,
                     'cache_control': {'type': 'ephemeral'}}],
            messages=[{'role': 'user', 'content': content}],
            output_config={'effort': self.effort,
                           'format': {'type': 'json_schema', 'schema': OUTPUT_SCHEMA}},
        )
        if self.use_fallback:
            return await self.client.beta.messages.create(
                betas=[FALLBACK_BETA], fallbacks='default', **kwargs)
        return await self.client.messages.create(**kwargs)

    async def interpret(self, text: str, scene: dict, place_targets: list,
                        history: Optional[list] = None) -> Command:
        if not text:
            return Command('none', reply='発話が空でした')
        anthropic = self._anthropic
        t0 = time.monotonic()
        try:
            response = await self._call(build_context(text, scene, place_targets, history))
        except anthropic.AuthenticationError:
            return self._error('API キーが無効です (ANTHROPIC_API_KEY を確認)')
        except anthropic.PermissionDeniedError as e:
            return self._error(f'この API キーでは使えません: {e.message}')
        except anthropic.NotFoundError:
            return self._error(f'モデル {self.model} が見つかりません (LLM_MODEL を確認)')
        except anthropic.RateLimitError:
            return self._error('レート制限に当たりました。少し待ってからもう一度')
        except anthropic.APITimeoutError:
            return self._error('LLM の応答が時間切れでした')
        except anthropic.APIStatusError as e:
            return self._error(f'API エラー ({e.status_code}): {e.message}')
        except anthropic.APIConnectionError:
            return self._error('LLM に接続できません (ネットワークを確認)')
        except anthropic.AnthropicError as e:   # キーが未設定のときなど
            return self._error(str(e))

        meta = {'model': getattr(response, 'model', self.model),
                'elapsed_ms': int((time.monotonic() - t0) * 1000)}
        usage = getattr(response, 'usage', None)
        if usage is not None:
            meta['input_tokens'] = getattr(usage, 'input_tokens', None)
            meta['output_tokens'] = getattr(usage, 'output_tokens', None)

        if response.stop_reason == 'refusal':
            command = Command('none', reply='この発話は LLM が処理を断りました')
        elif response.stop_reason == 'max_tokens':
            command = Command('none', reply='LLM の応答が途中で切れました')
        else:
            raw = next((b.text for b in response.content if b.type == 'text'), '')
            try:
                data = json.loads(raw)
                if not isinstance(data, dict):
                    raise ValueError('not an object')
            except ValueError:
                log.warning('LLM の出力を JSON として読めない: %r', raw[:200])
                command = Command('none', reply='LLM の応答を読めませんでした')
            else:
                command = validate(data, scene, place_targets)
        command.meta = meta
        log.info('utterance %r -> %s object=%s place=%s (%d ms)', text, command.action,
                 command.object_id, command.place_id, meta['elapsed_ms'])
        return command

    def _error(self, message: str) -> Command:
        log.warning('LLM: %s', message)
        return Command('none', reply=f'LLM エラー: {message}', meta={'error': True})


def make_interpreter() -> CommandInterpreter:
    mode = os.environ.get('LLM', 'auto').lower()
    if mode == 'keyword':
        return KeywordInterpreter()
    has_key = bool(os.environ.get('ANTHROPIC_API_KEY') or os.environ.get('ANTHROPIC_AUTH_TOKEN'))
    try:
        import anthropic  # noqa: F401
    except ImportError:
        if mode == 'claude':
            raise RuntimeError('LLM=claude だが anthropic が入っていない (pip install anthropic)')
        log.warning('anthropic が入っていないので LLM なし (keyword) で動く')
        return KeywordInterpreter()
    if mode == 'auto' and not has_key:
        log.warning('ANTHROPIC_API_KEY が無いので LLM なし (keyword) で動く')
        return KeywordInterpreter()
    return ClaudeInterpreter()
