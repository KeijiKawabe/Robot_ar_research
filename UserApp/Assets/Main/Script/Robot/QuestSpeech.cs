using System;
using System.Net.Http;
using System.Threading;
using UnityEngine;
using UnityEngine.UI;
using UnityEngine.XR;
using Keyboard = UnityEngine.InputSystem.Keyboard;

public sealed class QuestSpeech : MonoBehaviour
{
    // USB + adb reverse tcp:8001 tcp:8001 (Editor は直接接続)
    const string Endpoint = "http://127.0.0.1:8001/transcribe";
    const int Rate = 16000;
    const int Limit = 15;
    const float AnswerWindow = 10; // 聞き返しのあと、呼びかけなしで答えられる秒数
    readonly HttpClient client = new HttpClient { Timeout = TimeSpan.FromSeconds(30) };
    AudioClip clip;
    [SerializeField] bool useWakeWord = true;
    [SerializeField] string[] wakeWords = { "ねえロボット", "ねぇロボット", "ねーロボット" };
    [SerializeField, Range(0.001f, 0.1f)] float voiceThreshold = 0.008f;

    const int Block = Rate / 50; // 20 ms
    const int PreRoll = Block * 12;
    const int Silence = Rate * 4 / 5;
    float hideAt, listenUntil, retryAt;
    bool held, manual, paused, sending;
#if UNITY_ANDROID && !UNITY_EDITOR
    bool requestedPermission;
#endif
    int cursor, available, frames, quiet, voiced;
    float[] block;
    CancellationTokenSource session;
    byte[] pending;
    bool pendingManual;
    Text caption;
    Font font;
    RobotDialog dialog;

    [Serializable]
    class Transcript { public string text = ""; public int elapsed_ms = 0; }

    void Start()
    {
        var panel = new GameObject("Speech", typeof(Canvas), typeof(Image));
        panel.transform.SetParent(Camera.main.transform, false); // 目線に追従 (GhostPreview と同じ)
        panel.GetComponent<Canvas>().renderMode = RenderMode.WorldSpace;
        panel.GetComponent<Image>().color = new Color(0.02f, 0.04f, 0.07f, 0.88f);
        var rect = panel.GetComponent<RectTransform>();
        rect.sizeDelta = new Vector2(960, 150);
        rect.localPosition = new Vector3(0, 0.15f, 1.2f); // GhostPreview の操作説明のすぐ下
        rect.localScale = Vector3.one * 0.00085f;
        caption = new GameObject("Transcript", typeof(Text)).GetComponent<Text>();
        caption.transform.SetParent(rect, false);
        caption.rectTransform.sizeDelta = new Vector2(910, 138);
        font = Font.CreateDynamicFontFromOSFont(
            new[] { "Meiryo", "Yu Gothic", "Noto Sans CJK JP", "Noto Sans CJK", "Arial" }, 42);
        caption.font = font;
        caption.fontSize = 42;
        caption.alignment = TextAnchor.MiddleCenter;
        caption.supportRichText = false;
        caption.resizeTextForBestFit = true;
        caption.resizeTextMinSize = 22;
        caption.resizeTextMaxSize = 42;
        Show(useWakeWord ? WakeHint : "Hold B / V to speak");
        dialog = gameObject.AddComponent<RobotDialog>();
        dialog.Message = OnDialog;
    }

    void OnDialog(string message, float seconds, bool ask)
    {
        if (manual || paused) return; // 録音中の表示を優先する
        if (ask && useWakeWord) listenUntil = Time.unscaledTime + AnswerWindow;
        Show(ask && !useWakeWord ? message + "\nB を押しながら答えてください" : message, seconds);
    }

    void Show(string message, float seconds = 5)
    {
        caption.text = message;
        caption.transform.parent.gameObject.SetActive(true);
        hideAt = Time.unscaledTime + seconds;
    }

    string WakeHint => wakeWords.Length > 0 ? $"「{wakeWords[0]}」で音声入力 / B・V 長押し" : "Hold B / V to speak";

    void Update()
    {
        if (paused) return;
        if (Time.unscaledTime >= hideAt && caption.isActiveAndEnabled)
            caption.transform.parent.gameObject.SetActive(false);

        InputDevices.GetDeviceAtXRNode(XRNode.RightHand)
            .TryGetFeatureValue(CommonUsages.secondaryButton, out bool pressed);
        pressed |= Keyboard.current?.vKey.isPressed == true;
        bool startManual = pressed && !held;
        held = pressed;
        if (!clip && (startManual || (useWakeWord && Time.unscaledTime >= retryAt)))
            Begin();
        if (!clip) return;

        if (startManual)
        {
            manual = true;
            listenUntil = 0;
            frames = quiet = voiced = 0;
            Show("Recording...", Limit + 1);
        }

        int position = Microphone.GetPosition(null);
        if (position < 0 || !Microphone.IsRecording(null))
        {
            StopMic();
            retryAt = Time.unscaledTime + 2;
            Show("Microphone unavailable");
            return;
        }
        while ((position - cursor + clip.samples) % clip.samples >= Block)
        {
            if (!clip.GetData(block, cursor))
            {
                StopMic();
                retryAt = Time.unscaledTime + 2;
                Show("Unsupported microphone format");
                return;
            }
            cursor = (cursor + Block) % clip.samples;
            available = Mathf.Min(available + Block, PreRoll + Block);
            if (manual) frames += Block;
            else if (useWakeWord) DetectSpeech();
            if (frames >= Limit * Rate || quiet >= Silence) Finish();
        }
        if (manual && !pressed) Finish();
        if (!useWakeWord && !manual) StopMic();
        if (listenUntil > 0 && Time.unscaledTime >= listenUntil && frames == 0 && !sending)
        {
            listenUntil = 0;
            Show(WakeHint);
        }
    }

    void DetectSpeech()
    {
        float energy = 0;
        foreach (float sample in block) energy += sample * sample;
        if (energy >= voiceThreshold * voiceThreshold * block.Length)
        {
            if (frames == 0) frames = available - Block;
            voiced += Block;
            quiet = 0;
        }
        else if (frames > 0) quiet += Block;
        if (frames > 0 || voiced > 0) frames += Block;
    }

    void Begin()
    {
        retryAt = Time.unscaledTime + 2;
#if UNITY_ANDROID && !UNITY_EDITOR
        if (!UnityEngine.Android.Permission.HasUserAuthorizedPermission(UnityEngine.Android.Permission.Microphone))
        {
            if (!requestedPermission)
            {
                requestedPermission = true;
                UnityEngine.Android.Permission.RequestUserPermission(UnityEngine.Android.Permission.Microphone);
            }
            Show("Allow microphone in app permissions");
            return;
        }
#endif
        if (Microphone.devices.Length == 0) { Show("No microphone"); return; }
        clip = Microphone.Start(null, true, Limit + 2, Rate);
        if (!clip) { Show("Microphone unavailable"); return; }
        if (clip.frequency != Rate)
        {
            StopMic();
            Show("Unsupported microphone format");
            return;
        }
        block = new float[Block * clip.channels];
        if (useWakeWord) Show(WakeHint);
    }

    void Finish()
    {
        int count = frames;
        bool wasManual = manual;
        bool noise = !manual && voiced < Rate / 10;
        manual = false;
        frames = quiet = voiced = available = 0;
        if (noise || count < Rate / 5)
        {
            if (wasManual) Show("Hold longer");
            return;
        }
        int channels = clip.channels;
        var samples = new float[count * channels];
        if (!clip.GetData(samples, (cursor - count + clip.samples) % clip.samples))
        {
            Show("Unsupported microphone format");
            return;
        }
        var pcm = new byte[count * 2];
        for (int i = 0; i < count; i++)
        {
            float sum = 0;
            for (int c = 0; c < channels; c++) sum += samples[i * channels + c];
            short value = (short)(Mathf.Clamp(sum / channels, -1, 1) * 32767);
            pcm[i * 2] = (byte)value;
            pcm[i * 2 + 1] = (byte)(value >> 8);
        }

        // Keep the next utterance while Whisper is still recognizing the wake word.
        if (sending)
        {
            if (pending == null || wasManual)
            {
                pending = pcm;
                pendingManual = wasManual;
            }
            return;
        }
        Send(pcm, wasManual);
    }

    async void Send(byte[] pcm, bool wasManual)
    {
        session ??= new CancellationTokenSource();
        var token = session.Token;
        sending = true;
        bool listening = listenUntil > 0; // 聞き返す前に拾った声は答えとして扱わない
        if (wasManual || listening) Show("Transcribing...", 31);
        try
        {
            using var body = new ByteArrayContent(pcm);
            body.Headers.ContentType = new System.Net.Http.Headers.MediaTypeHeaderValue("application/octet-stream");
            using var response = await client.PostAsync(Endpoint, body, token);
            response.EnsureSuccessStatusCode();
            var result = JsonUtility.FromJson<Transcript>(await response.Content.ReadAsStringAsync());
            if (token.IsCancellationRequested || manual) return;
            string text = result.text?.Trim() ?? "";
            if (!wasManual)
            {
                if (TryStripWakeWord(text, wakeWords, out string rest))
                {
                    if (rest.Length == 0)
                    {
                        listenUntil = Time.unscaledTime + 6;
                        Show("どうぞ、お話しください", 7);
                        return;
                    }
                    text = rest;
                }
                else if (!listening) return;
            }
            listenUntil = 0;
            Show(text.Length == 0 ? "No speech detected" : text);
            Debug.Log($"[QuestSpeech] {result.elapsed_ms} ms: {text}");
            if (text.Length > 0) dialog.Send(text);
        }
        catch (Exception e)
        {
            if (token.IsCancellationRequested) return;
            listenUntil = 0;
            Debug.LogWarning($"[QuestSpeech] {e.Message}");
            Show("Check speech server / adb reverse");
        }
        finally
        {
            if (!token.IsCancellationRequested)
            {
                sending = false;
                if (pending != null)
                {
                    var next = pending;
                    pending = null;
                    Send(next, pendingManual);
                }
            }
        }
    }

    // Match only at the beginning. Keep the original spelling of the command.
    internal static bool TryStripWakeWord(string text, string[] words, out string rest)
    {
        static bool Separator(char c) => char.IsWhiteSpace(c) || char.IsPunctuation(c);
        static char Fold(char c) => c >= 'ァ' && c <= 'ヶ' ? (char)(c - 0x60) : char.ToLowerInvariant(c);
        int best = 0;
        foreach (string word in words)
        {
            if (string.IsNullOrWhiteSpace(word)) continue;
            int i = 0;
            bool matched = false;
            foreach (char c in word)
            {
                if (Separator(c)) continue;
                while (i < text.Length && Separator(text[i])) i++;
                matched = i < text.Length && Fold(text[i]) == Fold(c);
                if (!matched) break;
                i++;
            }
            if (matched) best = Math.Max(best, i);
        }
        rest = text;
        if (best == 0) return false;
        while (best < text.Length && Separator(text[best])) best++;
        rest = text.Substring(best);
        return true;
    }

    void StopMic()
    {
        if (clip)
        {
            Microphone.End(null);
            Destroy(clip);
            clip = null;
        }
        cursor = available = frames = quiet = voiced = 0;
        manual = false;
    }

    void OnApplicationPause(bool value)
    {
        paused = value;
        if (paused) CancelRecording();
    }

    void OnDisable() { CancelRecording(); }
    void CancelRecording()
    {
        StopMic();
        session?.Cancel();
        session?.Dispose();
        session = null;
        pending = null;
        sending = held = false;
        listenUntil = retryAt = 0;
    }

    void OnDestroy()
    {
        client.Dispose();
        if (caption) Destroy(caption.transform.parent.gameObject);
        if (font) Destroy(font);
    }
}
