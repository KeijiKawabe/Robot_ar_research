using System.Collections;
using UnityEngine;
using UnityEngine.Rendering;

/// <summary>
/// 物体の色を薄く (半透明に) する。DetectedObject のルートに付ける。
/// 子にある Renderer すべての色の alpha を変える。
///
/// 使い方:
///   - Inspector の Alpha スライダー (Play 中に反映)。1 = 不透明、0 = 見えない
///   - スクリプトから: GetComponent<ObjectFade>().SetAlpha(0.3f);  /  FadeTo(0.3f, 0.5f);
///
/// URP の Lit / Unlit (Opaque のマテリアルでもよい) を想定。alpha が 1 未満になったときだけ
/// マテリアルの複製を Transparent に切り替え、1 に戻すと元の Opaque に戻す。
/// 元のマテリアル (アセット) は書き換えない。
/// </summary>
[DisallowMultipleComponent]
public class ObjectFade : MonoBehaviour
{
    [SerializeField, Range(0f, 1f)] float alpha = 1f;

    [Tooltip("半透明のときに影を落とさない")]
    [SerializeField] bool disableShadowsWhenFaded = true;

    static readonly int BaseColorId = Shader.PropertyToID("_BaseColor");
    static readonly int ColorId = Shader.PropertyToID("_Color");
    static readonly int SurfaceId = Shader.PropertyToID("_Surface");
    static readonly int BlendId = Shader.PropertyToID("_Blend");
    static readonly int SrcBlendId = Shader.PropertyToID("_SrcBlend");
    static readonly int DstBlendId = Shader.PropertyToID("_DstBlend");
    static readonly int SrcBlendAlphaId = Shader.PropertyToID("_SrcBlendAlpha");
    static readonly int DstBlendAlphaId = Shader.PropertyToID("_DstBlendAlpha");
    static readonly int ZWriteId = Shader.PropertyToID("_ZWrite");

    class Entry
    {
        public Renderer renderer;
        public Material[] originals;   // 共有マテリアル (アセット)
        public Material[] instances;   // 実行時の複製
        public Color[] baseColors;     // 元の色
        public ShadowCastingMode shadowMode;
    }

    Entry[] entries;
    bool transparentNow;
    Coroutine fadeRoutine;

    public float Alpha => alpha;

    void Awake()
    {
        var renderers = GetComponentsInChildren<Renderer>(true);
        entries = new Entry[renderers.Length];
        for (int i = 0; i < renderers.Length; i++)
        {
            var r = renderers[i];
            var originals = r.sharedMaterials;
            var instances = new Material[originals.Length];
            var colors = new Color[originals.Length];
            for (int m = 0; m < originals.Length; m++)
            {
                if (originals[m] == null) continue;
                instances[m] = new Material(originals[m]) { name = originals[m].name + " (Fade)" };
                colors[m] = GetColor(originals[m]);
            }
            entries[i] = new Entry
            {
                renderer = r, originals = originals, instances = instances,
                baseColors = colors, shadowMode = r.shadowCastingMode,
            };
        }
        Apply();
    }

    void OnValidate()
    {
        if (Application.isPlaying && entries != null) Apply();
    }

    void OnDestroy()
    {
        if (entries == null) return;
        foreach (var e in entries)
            foreach (var mat in e.instances)
                if (mat != null) Destroy(mat);
    }

    /// <summary>すぐに alpha を変える (0〜1)。</summary>
    public void SetAlpha(float value)
    {
        if (fadeRoutine != null) { StopCoroutine(fadeRoutine); fadeRoutine = null; }
        alpha = Mathf.Clamp01(value);
        Apply();
    }

    /// <summary>duration 秒かけて alpha を変える。</summary>
    public void FadeTo(float value, float duration)
    {
        if (fadeRoutine != null) StopCoroutine(fadeRoutine);
        if (duration <= 0f || !isActiveAndEnabled) { SetAlpha(value); return; }
        fadeRoutine = StartCoroutine(FadeRoutine(Mathf.Clamp01(value), duration));
    }

    IEnumerator FadeRoutine(float target, float duration)
    {
        float start = alpha;
        for (float t = 0f; t < duration; t += Time.deltaTime)
        {
            alpha = Mathf.Lerp(start, target, t / duration);
            Apply();
            yield return null;
        }
        alpha = target;
        Apply();
        fadeRoutine = null;
    }

    void Apply()
    {
        if (entries == null) return;
        bool wantTransparent = alpha < 0.999f;

        foreach (var e in entries)
        {
            if (e.renderer == null) continue;

            if (!wantTransparent)
            {
                // 不透明に戻すときは元のマテリアルに差し戻す (描画コストも元どおり)
                if (transparentNow) e.renderer.sharedMaterials = e.originals;
                e.renderer.shadowCastingMode = e.shadowMode;
                continue;
            }

            for (int m = 0; m < e.instances.Length; m++)
            {
                var mat = e.instances[m];
                if (mat == null) continue;
                if (!transparentNow) MakeTransparent(mat);
                var c = e.baseColors[m];
                c.a *= alpha;
                SetColor(mat, c);
            }
            if (!transparentNow) e.renderer.sharedMaterials = e.instances;
            e.renderer.shadowCastingMode = disableShadowsWhenFaded ? ShadowCastingMode.Off : e.shadowMode;
        }
        transparentNow = wantTransparent;
    }

    static Color GetColor(Material mat)
    {
        if (mat.HasProperty(BaseColorId)) return mat.GetColor(BaseColorId);
        if (mat.HasProperty(ColorId)) return mat.GetColor(ColorId);
        return Color.white;
    }

    static void SetColor(Material mat, Color c)
    {
        if (mat.HasProperty(BaseColorId)) mat.SetColor(BaseColorId, c);
        if (mat.HasProperty(ColorId)) mat.SetColor(ColorId, c);
    }

    // URP Lit / Unlit を Surface Type = Transparent, Blend = Alpha にするのと同じ設定
    static void MakeTransparent(Material mat)
    {
        if (mat.HasProperty(SurfaceId)) mat.SetFloat(SurfaceId, 1f);
        if (mat.HasProperty(BlendId)) mat.SetFloat(BlendId, 0f);
        if (mat.HasProperty(SrcBlendId)) mat.SetFloat(SrcBlendId, (float)BlendMode.SrcAlpha);
        if (mat.HasProperty(DstBlendId)) mat.SetFloat(DstBlendId, (float)BlendMode.OneMinusSrcAlpha);
        if (mat.HasProperty(SrcBlendAlphaId)) mat.SetFloat(SrcBlendAlphaId, (float)BlendMode.One);
        if (mat.HasProperty(DstBlendAlphaId)) mat.SetFloat(DstBlendAlphaId, (float)BlendMode.OneMinusSrcAlpha);
        if (mat.HasProperty(ZWriteId)) mat.SetFloat(ZWriteId, 0f);
        mat.SetOverrideTag("RenderType", "Transparent");
        mat.EnableKeyword("_SURFACE_TYPE_TRANSPARENT");
        mat.DisableKeyword("_ALPHATEST_ON");
        mat.DisableKeyword("_ALPHAPREMULTIPLY_ON");
        mat.SetShaderPassEnabled("DepthOnly", false);
        mat.renderQueue = (int)RenderQueue.Transparent;
    }
}
