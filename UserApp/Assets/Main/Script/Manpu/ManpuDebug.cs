using UnityEngine;

/// <summary>
/// 漫符の見た目を PC だけで確かめる (ROS も Quest も不要)。Scenes/ManpuDebug.unity を開いて再生する。
/// 箱が障害物に近づいて止まり、当たった点に漫符が出る。
/// </summary>
public sealed class ManpuDebug : MonoBehaviour
{
    [Tooltip("Resources/Manpu の Prefab 名")]
    [SerializeField] string pattern = "collision";
    [SerializeField] float approachTime = 1.5f;

    static readonly Vector3 From = new Vector3(-.3f, .15f, 0), Contact = new Vector3(-.04f, .15f, 0);
    const float BoxSize = .04f;
    Transform box;
    GameObject manpu;
    float startedAt;

    void Start()
    {
        Cube("Desk", new Vector3(0, -.01f, 0), new Vector3(1, .02f, .6f), new Color(.55f, .5f, .45f));
        Cube("Obstacle", new Vector3(0, .1f, 0), new Vector3(.08f, .2f, .08f), new Color(.5f, .55f, .62f));
        box = Cube("Box", From, Vector3.one * BoxSize, new Color(1f, .65f, .06f));
        Replay();
    }

    static Transform Cube(string name, Vector3 position, Vector3 size, Color color)
    {
        var cube = GameObject.CreatePrimitive(PrimitiveType.Cube);
        cube.name = name;
        cube.transform.position = position;
        cube.transform.localScale = size;
        cube.GetComponent<Renderer>().material.color = color;
        return cube.transform;
    }

    void Replay()
    {
        if (manpu) Destroy(manpu);
        manpu = null;
        startedAt = Time.time;
    }

    void Update()
    {
        float t = Mathf.Clamp01((Time.time - startedAt) / approachTime);
        box.position = Vector3.Lerp(From, Contact + Vector3.left * (BoxSize / 2), t);
        if (t < 1 || manpu) return;
        var prefab = Resources.Load<GameObject>("Manpu/" + pattern);
        if (prefab) manpu = Instantiate(prefab, Contact, Quaternion.identity);
        else
        {
            Debug.LogError($"[ManpuDebug] Resources/Manpu/{pattern}.prefab がありません");
            enabled = false;
        }
    }

    void OnGUI()
    {
        if (GUI.Button(new Rect(20, 20, 160, 40), "もう一度再生")) Replay();
    }
}
