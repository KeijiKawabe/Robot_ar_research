using System;
using System.IO;
using System.Net.Http;
using System.Net.WebSockets;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using UnityEngine;

/// <summary>
/// 文字起こしした指示を操作サーバー (Backend/server の /ws) に送り、返答と進行状況を文字で返す。
/// 動かす前の確認は GhostPreview が受け持つ。QuestSpeech が実行時に追加する。
/// </summary>
public sealed class RobotDialog : MonoBehaviour
{
    // USB + adb reverse tcp:8000 tcp:8000 (Editor は直接接続)
    const string Host = "127.0.0.1:8000";
    const float LostAfter = 180; // この秒数イベントが無ければ、次の指示を受け付ける

    [Serializable] class Runtime { public string mode = "", run_id = ""; public bool starting, ghost; }
    [Serializable] class Utterance { public string type = "utterance", source = "quest", text; public bool ack = true; }
    [Serializable] class Event { public string type, request_id, stage, state, reply, message; }

    /// <summary>表示する文、秒数、続けて声の答えを待つか。</summary>
    public Action<string, float, bool> Message;

    readonly HttpClient http = new HttpClient { Timeout = TimeSpan.FromSeconds(5) };
    CancellationTokenSource session;
    ClientWebSocket socket;
    string requestId = "";
    bool waiting, ghost;
    float lastEvent;

    void OnEnable()
    {
        session = new CancellationTokenSource();
        Run(session.Token);
    }

    void OnDisable()
    {
        session.Cancel();
        session.Dispose();
        waiting = false;
    }

    void OnDestroy() => http.Dispose();

    void Say(string text, float seconds = 6, bool ask = false) => Message?.Invoke(text, seconds, ask);

    async void Run(CancellationToken token)
    {
        while (!token.IsCancellationRequested)
        {
            try
            {
                // run_id は起動ごとに変わる。Real では一致しない接続をサーバーが拒否する。
                using var response = await http.GetAsync($"http://{Host}/api/runtime", token);
                response.EnsureSuccessStatusCode();
                var info = JsonUtility.FromJson<Runtime>(await response.Content.ReadAsStringAsync());
                if (!info.starting)
                {
                    using var ws = new ClientWebSocket();
                    await ws.ConnectAsync(new Uri($"ws://{Host}/ws?run={info.run_id}"), token);
                    ghost = info.ghost;
                    socket = ws;
                    Say($"接続しました: {ModeName(info.mode)}");
                    await Receive(ws, token);
                }
            }
            catch (Exception e)
            {
                if (token.IsCancellationRequested) return;
                Debug.Log($"[RobotDialog] {e.Message}");
            }
            socket = null;
            if (token.IsCancellationRequested) return;
            if (waiting)
            {
                waiting = false;
                Say("サーバーとの接続が切れました\nロボットの状態を PC で確認してください", 15);
            }
            try { await Task.Delay(3000, token); }
            catch (OperationCanceledException) { return; }
        }
    }

    static string ModeName(string mode) =>
        mode == "real" ? "Real（実機）" : mode == "simulation" ? "Simulation" : "Mock（ダミー）";

    async Task Receive(ClientWebSocket ws, CancellationToken token)
    {
        var buffer = new byte[16384];
        using var data = new MemoryStream();
        while (ws.State == WebSocketState.Open)
        {
            var part = await ws.ReceiveAsync(new ArraySegment<byte>(buffer), token);
            if (part.MessageType == WebSocketMessageType.Close) return;
            data.Write(buffer, 0, part.Count);
            if (!part.EndOfMessage) continue;
            string json = Encoding.UTF8.GetString(data.GetBuffer(), 0, (int)data.Length);
            data.SetLength(0);
            Handle(JsonUtility.FromJson<Event>(json));
        }
    }

    public async void Send(string text)
    {
        var ws = socket;
        if (ws == null || ws.State != WebSocketState.Open)
        {
            Say($"{text}\nサーバーに未接続です。PC の起動と USB を確認してください", 8);
            return;
        }
        if (waiting && Time.unscaledTime - lastEvent < LostAfter)
        {
            Say("前の指示を処理しています。終わってから話してください");
            return;
        }
        waiting = true;
        requestId = "";
        lastEvent = Time.unscaledTime;
        try
        {
            var bytes = Encoding.UTF8.GetBytes(JsonUtility.ToJson(new Utterance { text = text }));
            await ws.SendAsync(new ArraySegment<byte>(bytes), WebSocketMessageType.Text, true, session.Token);
        }
        catch (Exception e)
        {
            if (!this || !isActiveAndEnabled) return;
            waiting = false;
            Debug.LogWarning($"[RobotDialog] {e.Message}");
            Say("指示を送れませんでした。もう一度話してください");
        }
    }

    void Handle(Event e)
    {
        if (!waiting) return;
        // サーバーは全員に配信するので、自分の指示の ID だけを追う。
        if (e.type == "utterance_ack")
        {
            requestId = e.request_id;
            return;
        }
        if (e.type != "task_event" || requestId.Length == 0 || e.request_id != requestId) return;
        lastEvent = Time.unscaledTime;
        switch (e.state)
        {
            case "interpreting": Say("考えています...", 60); break;
            case "resolved":
                Say($"承知しました。{e.reply}" + (ghost ? "\n動きを計画して表示します" : ""), 30);
                break;
            case "needs_input": Finish(e.reply, 11, true); break;
            // 動きは障害物に当たる所で止まっている。答えは次の指示として送り、サーバーが同じ運搬に結び付ける。
            case "needs_route": Finish(e.message, 11, true); break;
            case "ignored":
            case "error": Finish(e.reply); break;
            case "rejected":
            case "failed": Finish($"実行できませんでした\n{e.message}", 15); break;
            case "no_executor": Finish("ロボット側が起動していません", 10); break;
            case "succeeded": Finish("完了しました"); break;
            case "awaiting_confirmation":
                Say("動きを確認してください\nよければ再生後に A を長押し", 120);
                break;
            case "sent":
            case "accepted":
            case "preview": break; // 直前の返答を残す
            case "verifying": Say("置いた位置を確認しています...", 30); break;
            default: Say("実行中です...", 60); break;
        }
    }

    void Finish(string text, float seconds = 8, bool ask = false)
    {
        waiting = false;
        Say(text, seconds, ask);
    }
}
