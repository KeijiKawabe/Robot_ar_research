using System.Collections.Generic;
using UnityEngine;
using UnityEngine.Rendering;

/// <summary>
/// 衝突の漫符: ウニフラッシュ (黄色に赤のふち) + 周りの短い放射線 (星は stars で足せる)。
/// 衝突した点に置くと一気に広がり、消されるまでユーザーの方を向いて残る。
/// 大きさや本数は Resources/Manpu/collision.prefab の Inspector で変えられる。
/// </summary>
public sealed class CollisionManpu : MonoBehaviour
{
    [Tooltip("放射線の先までの直径 [m]")]
    [SerializeField, Range(.05f, .6f)] float diameter = .22f;
    [Tooltip("広がりきるまでの秒数")]
    [SerializeField, Range(.02f, 1f)] float popTime = .2f;
    [SerializeField, Range(6, 24)] int spikes = 13;
    [SerializeField, Range(0, 40)] int rays = 18;
    [Tooltip("星の数。0 で星なし")]
    [SerializeField, Range(0, 3)] int stars = 0;
    [SerializeField] int seed = 7;

    static readonly Color Ink = new Color(.08f, .05f, .05f), Red = new Color(.93f, .13f, .08f),
        Yellow = new Color(1f, .87f, .08f), Core = new Color(1f, .98f, .72f);

    readonly List<Vector3> points = new();
    readonly List<Color> colors = new();
    readonly List<int> triangles = new();
    Mesh mesh;
    Material material;
    float shownAt;

    void Awake()
    {
        mesh = new Mesh { name = "Collision manpu" };
        // 頂点の色で塗る。アームや箱の中に埋もれないように、奥行きに関係なく手前に描く。
        material = new Material(Shader.Find("UI/Default")) { renderQueue = 4000 };
        material.SetInt("unity_GUIZTestMode", (int)CompareFunction.Always);
        gameObject.AddComponent<MeshFilter>().sharedMesh = mesh;
        var view = gameObject.AddComponent<MeshRenderer>();
        view.sharedMaterial = material;
        view.shadowCastingMode = ShadowCastingMode.Off;
        view.receiveShadows = false;
        Build();
    }

    void OnEnable()
    {
        shownAt = Time.unscaledTime;
        transform.localScale = Vector3.zero;
    }

    void OnValidate() { if (mesh) Build(); }

    void LateUpdate()
    {
        // 少し行き過ぎてから戻る (ポンと出る感じ)
        float t = Mathf.Clamp01((Time.unscaledTime - shownAt) / popTime) - 1;
        transform.localScale = Vector3.one * (diameter * (1 + 2.7f * t * t * t + 1.7f * t * t));
        if (Camera.main) transform.rotation = Quaternion.LookRotation(transform.position - Camera.main.transform.position, Camera.main.transform.up);
    }

    // 直径 1 の大きさで、XY 平面に奥から順に描く。
    void Build()
    {
        points.Clear();
        colors.Clear();
        triangles.Clear();
        var random = new System.Random(seed);
        float Vary(float low, float high) => Mathf.Lerp(low, high, (float)random.NextDouble());

        for (int i = 0; i < rays; i++)
        {
            float angle = (i + Vary(-.25f, .25f)) * 360f / rays;
            float from = Vary(.29f, .33f), to = Vary(.42f, .5f);
            Ray(angle, from - .004f, to + .006f, .0095f, Ink); // 明るい背景でも白い線が見えるようにふちを付ける
            Ray(angle, from, to, .0055f, Color.white);
        }

        var radii = new float[spikes * 2];
        for (int i = 0; i < radii.Length; i++) radii[i] = i % 2 == 0 ? Vary(.25f, .33f) : Vary(.15f, .175f);
        Burst(radii, 1.05f, Ink);
        Burst(radii, 1f, Red);
        Burst(radii, .7f, Yellow);
        Burst(radii, .34f, Core);

        var places = new[] { new Vector3(.30f, .34f, .13f), new Vector3(.43f, .20f, .06f), new Vector3(.17f, .45f, .05f) };
        for (int i = 0; i < Mathf.Min(stars, places.Length); i++)
        {
            Star(places[i], places[i].z * 1.25f, Ink);
            Star(places[i], places[i].z, Yellow);
        }

        mesh.Clear();
        mesh.SetVertices(points);
        mesh.SetColors(colors);
        mesh.SetTriangles(triangles, 0);
        mesh.RecalculateBounds();
    }

    static Vector3 Polar(float degrees, float radius) =>
        new Vector3(Mathf.Sin(degrees * Mathf.Deg2Rad), Mathf.Cos(degrees * Mathf.Deg2Rad)) * radius;

    int Add(Vector3 point, Color color)
    {
        points.Add(point);
        colors.Add(color);
        return points.Count - 1;
    }

    void Fan(Vector3 center, float[] radii, float scale, Color color)
    {
        int middle = Add(center, color);
        for (int i = 0; i < radii.Length; i++) Add(center + Polar(i * 360f / radii.Length, radii[i] * scale), color);
        for (int i = 0; i < radii.Length; i++)
            triangles.AddRange(new[] { middle, middle + 1 + i, middle + 1 + (i + 1) % radii.Length });
    }

    void Burst(float[] radii, float scale, Color color) => Fan(Vector3.zero, radii, scale, color);

    void Star(Vector3 place, float size, Color color)
    {
        var radii = new float[8];
        for (int i = 0; i < 8; i++) radii[i] = i % 2 == 0 ? size : size * .32f;
        Fan(new Vector3(place.x, place.y), radii, 1, color);
    }

    // 中心側が太く、外側が細い線
    void Ray(float angle, float from, float to, float half, Color color)
    {
        var side = Polar(angle + 90, half);
        int a = Add(Polar(angle, from) - side, color);
        Add(Polar(angle, from) + side, color);
        Add(Polar(angle, to) + side * .35f, color);
        Add(Polar(angle, to) - side * .35f, color);
        triangles.AddRange(new[] { a, a + 1, a + 2, a, a + 2, a + 3 });
    }

    void OnDestroy()
    {
        Destroy(mesh);
        Destroy(material);
    }
}
