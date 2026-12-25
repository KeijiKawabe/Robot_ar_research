using Meta.XR.MRUtilityKit;
using UnityEngine;

/// <summary>
/// 右コントローラーのスティックを押し込むたびに (button で変えられる)、MRUK まわりの確認用の表示を出したり消したりする。
///  - QR コードの枠 (<see cref="QRCodeBoxPlacer"/> の QROutline)
///  - 机の基準の線と軸 (<see cref="DeskQrReference"/> の DeskGuide)
///  - MRUK の EffectMesh (シーンにあれば。部屋・机の面の表示)
/// QR の読み取りと机の基準そのものは止めない (見た目だけ)。シーンのどこかに 1 つ付ける。
/// </summary>
public class OutlineToggle : MonoBehaviour
{
    [Tooltip("切り替えに使うボタン。RThumbstick = 右スティックの押し込み、LThumbstick = 左スティックの押し込み")]
    [SerializeField] OVRInput.RawButton button = OVRInput.RawButton.RThumbstick;

    [Tooltip("起動したときに表示しておくか")]
    [SerializeField] bool visibleOnStart = true;

    [Tooltip("QR コードの枠も一緒に切り替える")]
    [SerializeField] bool includeQrOutlines = true;

    [Tooltip("机の基準の線と軸 (DeskGuide) も一緒に切り替える")]
    [SerializeField] bool includeDeskGuide = true;

    [Tooltip("MRUK の EffectMesh (シーンにあれば) も一緒に切り替える")]
    [SerializeField] bool includeEffectMesh = true;

    [Tooltip("エディターで試すときのキー (Quest では button のボタン)")]
    [SerializeField] KeyCode editorKey = KeyCode.O;

    public bool Visible { get; private set; }

    void Start() => Apply(visibleOnStart);

    void Update()
    {
        // RawButton は利き手の設定に関係なく、物理的なボタンを指す
        if (OVRInput.GetDown(button) || Input.GetKeyDown(editorKey))
            Apply(!Visible);
    }

    public void Apply(bool visible)
    {
        Visible = visible;
        if (includeQrOutlines)
        {
            foreach (var placer in FindObjectsByType<QRCodeBoxPlacer>(FindObjectsSortMode.None))
                placer.OutlinesVisible = visible;
        }
        if (includeDeskGuide)
        {
            foreach (var desk in FindObjectsByType<DeskQrReference>(FindObjectsSortMode.None))
                desk.GuideVisible = visible;
        }
        if (includeEffectMesh)
        {
            foreach (var mesh in FindObjectsByType<EffectMesh>(FindObjectsSortMode.None))
                mesh.HideMesh = !visible;
        }
    }
}
