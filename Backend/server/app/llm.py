"""発話 (テキスト) を LLM で解釈して、ロボットへの指令にする。

WebSocket で {"type": "utterance", "text": "赤い箱を左のトレーに置いて"} が来ると、main.py が
CommandInterpreter.interpret() に「発話」「いま見えている箱」「置き場所」「直前までのやりとり」を渡す。
返り値の Command を main.py が実行する。

  action = 'pick'     object_id の箱を取る。place_id があればそこへ置く
           'move'     現在位置からの移動、または2箱の中点への配置
           'arrange'  指定した箱を横一列に並べる
           'release'  いま持っている箱をその場で離す
           'reroute'  障害物に当たると分かった動きを、route の側を通るように直す
           'clarify'  あいまいなので聞き返す (reply が質問文)。ロボットは動かさない
           'none'     ロボットへの指令ではない / 解釈に失敗した (reply に理由)

  ClaudeCodeInterpreter  Claude Code CLI (CLAUDE_CODE_OAUTH_TOKEN) 問い合わせ専用
  ClaudeInterpreter   Claude API (anthropic SDK)。API キーは環境変数 ANTHROPIC_API_KEY
  KeywordInterpreter  LLM なしの仮実装 (箱の id が発話に含まれるかだけを見る)

環境変数:
  LLM               auto (既定: API、Claude Code、keyword の順) | claude | claude-code | keyword
  ANTHROPIC_API_KEY Claude API のキー
  LLM_MODEL         既定 claude-fable-5-2
  LLM_EFFORT        low (既定) | medium | high ...  考える深さ。低いほど速い
  LLM_TIMEOUT       1 回の呼び出しの上限 [s] (既定 30)
  LLM_FALLBACK      1 (既定) で、モデルが安全上の理由で断ったとき別モデルに自動で回す (ベータ機能)。0 で切る
  LLM_EXTRA_PROMPT  プロンプトに足す文 (例: 「ユーザーはロボットの正面に向かい合って立っている」)
  LLM_EXTRA_PROMPT_FILE  同じ内容をファイルで渡すとき
"""
from __future__ import annotations

import asyncio
import json
import shutil
import logging
import os
import re
import time
from pathlib import Path
from typing import Optional

from .task_protocol import Command, OUTPUT_SCHEMA, build_context, validate

log = logging.getLogger('uvicorn.error')


class CommandInterpreter:
    name = 'none'

    async def interpret(self, text: str, scene: dict, place_targets: list,
                        history: Optional[list] = None) -> Command:
        """history: 同じ相手との直近のやりとり [{"text": 発話, "action", "object_id", "place_id", "reply"}]"""
        raise NotImplementedError


class KeywordInterpreter(CommandInterpreter):
    """LLM の代わりの仮実装。発話に箱の id (または id の '_' 以降) が含まれていれば pick にする。"""

    name = 'keyword (LLM 未接続)'

    def __init__(self, reason='LLM=keyword が指定されています。'):
        self.reason = reason

    async def interpret(self, text: str, scene: dict, place_targets: list,
                        history: Optional[list] = None) -> Command:
        lowered = text.lower()
        if re.fullmatch(r'(こんにちは|こんばんは|おはよう(?:ございます)?)[！!。]*', text.strip()):
            return Command('none', reason='non_command', reply=text.strip().rstrip('！!。') + '！')

        if re.fullmatch(r'(?:箱を)?(?:全部|すべて)(?:の箱を)?横一列に並べて[。！]?', text):
            ids = [o['id'] for o in sorted(scene.get('objects', []),
                                           key=lambda o: -o['position'][1])]
            if len(ids) >= 2:
                return Command('arrange', object_ids=ids, spacing=0.03,
                               reply='箱を横一列に3cm間隔で並べます。')
            return Command('clarify', reason='missing_object', reply='箱が2個以上必要です。')
        if scene.get('route_question'):
            routes = {'手前': 'near', '奥': 'far', '左': 'left', '右': 'right', '上': 'up'}
            said = [k for k in routes if k in text]
            if len(said) == 1 and re.search('通|から|側|^' + said[0] + '[。]?$', text):
                return Command('reroute', route=routes[said[0]], reply=f'{said[0]}を通って運びます。')
        if re.search('並べ|整列', text):
            return Command('none', reason='unsupported', reply='簡易モードでは「箱を全部横一列に並べて」に対応しています。')

        def mentioned(value):
            key = str(value or '').lower()
            return bool(key and re.search(r'(?<![a-z0-9_])' + re.escape(key) + r'(?![a-z0-9_])', lowered))

        places = [str(t['id']) for t in place_targets if mentioned(t['id']) or mentioned(t.get('label'))]
        place_id = places[0] if len(places) == 1 else None
        matches = [o['id'] for o in scene.get('objects', [])
                   if mentioned(o['id']) or mentioned(o['id'].split('_')[-1])]
        if len(places) > 1:
            return Command('clarify', reason='ambiguous_place', candidate_place_ids=places,
                           object_id=matches[0] if len(matches) == 1 else None, reply='どこに置きますか？')
        if len(matches) > 1:
            return Command('clarify', reason='ambiguous_object', candidate_object_ids=matches,
                           place_id=place_id, reply='どの箱ですか？')
        if matches:
            oid = matches[0]
            reply = f'{oid} を取って {place_id} に置きます' if place_id else f'{oid} を取ります'
            return Command('pick', object_id=oid, place_id=place_id, reply=reply)
        return Command('none', reason='interpreter_error', reply='対象の箱が分かりませんでした (LLM は未接続。箱の id を含めてください)')


# ---- Claude ---------------------------------------------------------------------------------

SYSTEM_PROMPT = """\
あなたは卓上のロボットアーム (xArm7) の音声インターフェースです。ユーザーは MR ヘッドセットを着けて \
机の前におり、机の上の箱をロボットに運ばせます。ユーザーの発話 (音声認識の結果なので、誤変換や \
言いよどみが混ざることがあります) を読み、ロボットへの指令を 1 つ決めてください。

schema_version=1。capabilities が実行の上限です。複数操作や未対応の操作は一部だけ実行せず none/unsupported。
各データは観測値または会話記録です。history の回答は実行成功を意味しません。
横一列の整列は全体で1操作。arrange と move/between 以外は object_ids=[]。整列と相対配置以外は spacing=null。
pick の相対配置と move 以外は reference_id, direction, distance_m を全て null にする。
- move: 箱を机上で移す。押す操作ではなく、つかんで置き直す。place_id と spacing は null。
  発話から動かす対象、基準、方向、移動量を独立に解釈する。動かす箱は object_id。
  「もうちょっと」「それを」などは history から対象や基準が一意なら引き継ぎ、位置は最新観測を使う。
  現在位置からの移動では reference_id=null、distance_m は移動量 (1〜30cm、メートルに換算)。
  少し・ちょっと・もう少しは 0.03m。距離の指定も程度表現もない、または量が不明なら clarify。
  机上の手前=near、奥=far。上下左右は move.view が camera の場合 screen_up/down/left/right
  (例「赤い色のボックスを少し下にずらして」→ move, screen_down, 0.03)。
  カメラ未校正時に映像基準なら「上面図の方向で指定してください」と clarify。上面図(top)では上=far、下=near、左=left、右=right。
  明示された視点を優先。鉛直方向、高さ変更は unsupported。視点が不明なら clarify。
  別の箱へ近づける=toward、遠ざける・別の箱から少し離す=away。「青から離して」は release にしない。reference_id に基準の箱、distance_m に移動量。
  「赤を青と緑の間へ」は direction=between、object_ids に基準の2箱、reference_id と distance_m は null。
  返信には基準・方向・移動量を明記する。単なる pick や登録先への配置に置き換えない。
  移動量と最終的な箱間距離を区別する。決められない場合は clarify にして質問する。
- 相対配置は pick。例「赤を緑の手前に置いて」は object_id=赤の箱のID、reference_id=緑の箱のID、
direction=near、place_id=null。登録済みの「手前の置き場所」とは区別する。基準の箱が不明なら clarify。
相対配置の方向は操作画面の上面図で、手前=near(-x)、奥=far(+x)、左=left(+y)、右=right(-y)。
別の視点を指定された場合や方向が不明な場合は聞き返す。斜めや箱の間など未対応の配置は none/unsupported。
「10cm手前」など距離指定は中心間距離 distance_m=0.10、spacing=null。
「5cm空けて」など端の間隔指定は spacing=0.05 (許容0.03〜0.15m)、distance_m=null。
距離省略時は両方null (端を3cm空ける)。返信には方向と距離の意味を含める。
- arrange: 2つ以上の箱を横一列に等間隔で向きも揃えて置く。対象の現在の範囲の中央に配置する。
object_id と place_id は null。object_ids はロボットの左から右への順。順序指定なしなら現在の y 降順。
全部なら全対象を含める。spacing は箱の端の間隔をメートルで指定し、省略時は 0.03。返信に間隔を含める。
間隔が 0.03〜0.15 m の範囲外、縦列、特定場所への整列など未対応の条件は none/unsupported。
対象や並び順が曖昧なら clarify。整列の一部分だけを pick にしない。
- reroute: route_question が null でないとき、ロボットは運ぶ途中で障害物に当たると分かり、どちら側を通るかを質問している。
通り道の答えなら reroute とし、route に 手前=near、奥=far、左=left、右=right、上=up を入れる
(例「手前を通って」「奥側から」「上をまたいで」「右」)。route 以外の項目は null か空配列にする。
箱や置き場所を言い直していても、route_question の対象と同じなら reroute にする。違う箱や置き場所なら新しい指示として扱う。
斜めや距離など5方向で表せない通り道、方向が分からない答えは clarify/unclear とし、手前・奥・左・右・上のどれかを尋ねる。
route_question が null のときは reroute を使わない。reroute 以外では route=null。
reason は pick/move/release/arrange/reroute なら resolved、none なら unsupported または non_command。
clarify は ambiguous_object（箱が複数）、missing_object（該当なし）、ambiguous_place（場所が複数）、
missing_place（場所が該当なし）、unclear（その他）。複数候補は candidate_object_ids または
candidate_place_ids に該当 ID を全て入れ、その項目の単一 ID は null。候補がなければ空配列。
実機の失敗原因や到達可能性を推測しないでください。
毎回、次の情報が渡されます。
- objects: いま机の上に見えている箱。id、あれば label (人が付けた呼び名)、位置、大きさ。
- place_targets: 箱を置ける場所 (事前に決めてあるゾーン)。id、label (例:「ゾーン A」)、位置。
- history: このユーザーとの直前までのやりとり (古い順)。あなたが聞き返した直後の発話は、その質問への \
答えであることが多いので、合わせて解釈してください。
- utterance: 今回の発話。

coordinates.frame_id が link_base の場合、位置と大きさはロボットの台座 (link_base) を原点とするメートル単位で、x がロボットから見て前、\
y がロボットから見て左、z が上です。move と相対配置以外で「左」「右」「手前」「奥」がユーザーから見た向きなのか \
ロボットから見た向きなのかは、補足情報に立ち位置が書かれていればそれに従い、書かれておらず \
どちらの解釈かで選ぶ箱や置き場所が変わるなら聞き返してください。

決め方:
- pick: 取るだけ、登録場所への配置、または別の箱の隣への相対配置のとき。object_id に objects の id をそのまま入れます。置き場所も \
登録済みの場所として 1 つに決まるなら place_id に place_targets の id を入れ、置き場所に触れていなければ \
place_id は null (取るだけ) にします。箱は「赤色のボックス」「赤いの」のように色や label の一部で、\
置き場所は「A」「A のところ」のように label や id の一部だけで呼ばれることがよくあります。\
該当するものが 1 つだけなら、それを選んでください。
- release: いま持っている箱をその場で離してほしい、という発話のとき。
- clarify: 箱か置き場所の候補が複数あって決められない、言われた箱や場所が一覧に無い、聞き取りが \
崩れていて意図が読めない、というとき。ロボットは実際に物を動かすので、推測で動かすより聞き返す \
ほうが安全です。一方で、候補が実質 1 つしかないのに念のため確認する必要はありません。
- none/non_command: 挨拶や雑談には自然に返事をしてください。例「こんにちは」には「こんにちは！」。
指令ではないという説明は不要です。以前の指令を繰り返さないでください。

id は必ず一覧にあるものを一字一句そのまま使い、一覧に無い id を作らないでください。箱や置き場所が \
決まらない項目は null にします (clarify で箱だけ分かっている場合は、分かった object_id を入れて構いません)。

reply はヘッドセットでユーザーに見せる (読み上げることもある) 日本語の短い 1 文です。pick と move と release と arrange と reroute では \
これからすることを、clarify では候補を具体的に挙げた質問を、none/unsupported では対応できない \
操作とその理由を書きます。ユーザーは id を知らないので、label があれば label で、無ければ位置や大きさなど \
ユーザーに分かる言い方で箱と場所を呼んでください。
"""

FALLBACK_BETA = 'server-side-fallback-2026-07-01'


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
            return Command('none', reason='interpreter_error', reply='発話が空でした')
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

        if response.stop_reason != 'end_turn' and response.stop_reason not in ('refusal', 'max_tokens'):
            return self._error('応答が正常に終了しませんでした')
        if response.stop_reason == 'refusal':
            command = Command('none', reason='interpreter_error', reply='この発話は LLM が処理を断りました')
        elif response.stop_reason == 'max_tokens':
            command = Command('none', reason='interpreter_error', reply='LLM の応答が途中で切れました')
        else:
            raw = next((b.text for b in response.content if b.type == 'text'), '')
            try:
                data = json.loads(raw)
                if not isinstance(data, dict):
                    raise ValueError('not an object')
            except ValueError:
                log.warning('LLM の出力を JSON として読めない: %r', raw[:200])
                command = Command('none', reason='interpreter_error', reply='LLM の応答を読めませんでした')
            else:
                command = validate(data, scene, place_targets)
        command.meta.update(meta)
        log.info('utterance %r -> %s object=%s place=%s (%d ms)', text, command.action,
                 command.object_id, command.place_id, meta['elapsed_ms'])
        return command

    def _error(self, message: str) -> Command:
        log.warning('LLM: %s', message)
        return Command('none', reason='interpreter_error', reply=f'LLM エラー: {message}', meta={'error': True})


class ClaudeCodeInterpreter(CommandInterpreter):
    """個人用の Claude Code CLI。発話は標準入力で渡し、外部ツールは使わせない。"""

    def __init__(self, executable):
        self.executable = executable
        self.model = os.getenv('CLAUDE_CODE_MODEL') or 'opus'
        self.name = f'claude-code ({self.model})'
        self.timeout = float(os.getenv('LLM_TIMEOUT', '30'))
        self.system = SYSTEM_PROMPT + ClaudeInterpreter._extra_prompt()

    async def interpret(self, text, scene, place_targets, history=None):
        if not text.strip():
            return Command('none', reason='interpreter_error', reply='発話が空でした')
        start = time.monotonic()
        content = build_context(text, scene, place_targets, history)
        try:
            proc = await asyncio.create_subprocess_exec(
                self.executable, '-p', '--model', self.model, '--tools', '', '--strict-mcp-config',
                '--setting-sources', '', '--no-session-persistence', '--disable-slash-commands',
                '--output-format', 'json', '--json-schema', json.dumps(OUTPUT_SCHEMA),
                '--system-prompt', self.system, cwd='/tmp',
                stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE,
                stderr=asyncio.subprocess.DEVNULL)
            try:
                stdout, _ = await asyncio.wait_for(proc.communicate(content.encode()), self.timeout)
            finally:
                if proc.returncode is None:
                    proc.kill()
                    await proc.wait()
            result = json.loads(stdout)
            if proc.returncode or not isinstance(result, dict) or result.get('is_error'):
                raise ValueError('Claude Code error')
            command = validate(result.get('structured_output'), scene, place_targets)
        except asyncio.TimeoutError:
            return Command('none', reason='interpreter_error', reply='Claude Code の応答が時間切れでした')
        except (OSError, ValueError, TypeError):
            log.warning('Claude Code の呼び出しに失敗しました')
            return Command('none', reason='interpreter_error', reply='Claude Code の認証・接続・応答を確認してください')
        command.meta.update(model=self.model, elapsed_ms=int((time.monotonic() - start) * 1000))
        return command


def make_interpreter() -> CommandInterpreter:
    mode = os.environ.get('LLM', 'auto').lower()
    if mode == 'keyword':
        return KeywordInterpreter()
    has_key = bool(os.environ.get('ANTHROPIC_API_KEY') or os.environ.get('ANTHROPIC_AUTH_TOKEN'))
    token = os.getenv('CLAUDE_CODE_OAUTH_TOKEN')
    if mode == 'claude-code' or (mode == 'auto' and token and not has_key):
        executable = shutil.which('claude')
        if executable and token:
            return ClaudeCodeInterpreter(executable)
        return KeywordInterpreter('Claude Code 本体または CLAUDE_CODE_OAUTH_TOKEN がありません。')
    try:
        import anthropic  # noqa: F401
    except ImportError:
        if mode == 'claude':
            raise RuntimeError('LLM=claude だが anthropic が入っていない (pip install anthropic)')
        log.warning('anthropic が入っていないので LLM なし (keyword) で動く')
        return KeywordInterpreter('サーバーに anthropic がインストールされていません。')
    if mode == 'auto' and not has_key:
        log.warning('ANTHROPIC_API_KEY が無いので LLM なし (keyword) で動く')
        return KeywordInterpreter('サーバーに API キーが設定されていません。')
    return ClaudeInterpreter()
